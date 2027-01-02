//! A part of the model in the solver: some of the particles, and what its goals do with them.

use std::sync::atomic::AtomicU64;
use std::sync::atomic::Ordering::Relaxed;

use glam::{DQuat, DVec3};

use super::near::{Grid, Near, cell_of};
use super::turns::Place;
use super::{Between, Contact, Model, Now};
use crate::collision::Obstacle;
use crate::physics::best_fit_plane;

/// Some of the particles, with all goals that hold any of them.
pub(super) struct Part {
    /// Its own particles in their order, then its guests.
    ids: Vec<usize>,
    own: usize,
    /// Which of its own others have as guests, or need for sums over all.
    shown: Vec<u32>,
    springs: Vec<PartSpring>,
    straightens: Vec<([u32; 3], f64)>,
    angles: Vec<([u32; 3], f64, f64)>,
    planars: Vec<(Vec<u32>, f64)>,
    shapes: Vec<PartShape>,
    /// Particles that pressure acts on.
    pressured: Vec<u32>,
    loads: Vec<(u32, DVec3)>,
    /// Whether any spring acts in tension only, so that weights differ from one iteration to the
    /// next.
    cables: bool,
    /// Sum of the weights of all goals up to pressure, if they stay the same.
    weights: Vec<f64>,
    traits: Vec<Traits>,
    contacts: Vec<Contact>,
    /// Particles near each of its own, by index, with the version of the grid they are from.
    near: Vec<usize>,
    near_starts: Vec<usize>,
    near_version: usize,

    pos: Vec<DVec3>,
    vel: Vec<DVec3>,
    move_sum: Vec<DVec3>,
    weight_sum: Vec<f64>,
    force: Vec<DVec3>,
    contact: Vec<bool>,
}

#[derive(Clone, Copy)]
struct PartSpring {
    a: u32,
    b: u32,
    rest_length: f64,
    strength: f64,
    tension_only: bool,
}

#[derive(Clone, Copy, Default)]
struct Traits {
    fixed: [bool; 3],
    any_fixed: bool,
    /// Drops its momentum when its goals turn it back.
    damped: bool,
}

struct PartShape {
    /// Corners, and for a target volume where the face's share goes (`usize::MAX` if another part
    /// sees to that).
    faces: Vec<([u32; 3], usize)>,
    /// Force on each corner for each unit of twice a face's area; 0 for none.
    pressure: f64,
    volume: Option<PartVolume>,
}

struct PartVolume {
    /// Which of `Between::volumes`.
    of: usize,
    strength: f64,
    /// Its own particles on the mesh, and where their shares in the gradient go.
    particles: Vec<(u32, usize)>,
    gradient: Vec<DVec3>,
}

impl Part {
    /// All parts, each with its share of the model.
    pub fn all(
        model: &Model,
        now: &Now,
        owners: &[usize],
        count: usize,
        between: &Between,
    ) -> Vec<Part> {
        let n = owners.len();
        let mut parts: Vec<Part> = (0..count).map(|_| Part::empty(model)).collect();
        for (i, &k) in owners.iter().enumerate() {
            parts[k].ids.push(i);
        }
        for part in &mut parts {
            part.own = part.ids.len();
        }
        // Where the particles are in the part being made: its number and their place in it.
        let mut inside = vec![(usize::MAX, 0u32); n];
        let goals = Shares::of(model, owners, count);
        let mut damped = vec![false; n];
        for g in model.angles {
            [g.a, g.b, g.c].iter().for_each(|&i| damped[i] = true);
        }
        model
            .planars
            .iter()
            .flat_map(|g| &g.points)
            .for_each(|&i| damped[i] = true);
        model
            .shapes
            .iter()
            .flat_map(|g| &g.particles)
            .for_each(|&i| damped[i] = true);
        for (k, (part, goals)) in parts.iter_mut().zip(goals).enumerate() {
            for (at, &i) in part.ids.iter().enumerate() {
                inside[i] = (k, at as u32);
            }
            let ids = &mut part.ids;
            let mut place = |i: usize| {
                if inside[i].0 != k {
                    inside[i] = (k, ids.len() as u32);
                    ids.push(i);
                }
                inside[i].1
            };
            part.springs = goals
                .springs
                .iter()
                .map(|&g| {
                    let s = &model.springs[g];
                    PartSpring {
                        a: place(s.a),
                        b: place(s.b),
                        rest_length: s.rest_length,
                        strength: s.strength,
                        tension_only: s.tension_only,
                    }
                })
                .collect();
            part.straightens = goals
                .straightens
                .iter()
                .map(|&g| {
                    let g = &model.straightens[g];
                    ([place(g.a), place(g.b), place(g.c)], g.strength)
                })
                .collect();
            part.angles = goals
                .angles
                .iter()
                .map(|&g| {
                    let g = &model.angles[g];
                    ([place(g.a), place(g.b), place(g.c)], g.target, g.strength)
                })
                .collect();
            part.planars = goals
                .planars
                .iter()
                .map(|&g| {
                    let g = &model.planars[g];
                    (g.points.iter().map(|&i| place(i)).collect(), g.strength)
                })
                .collect();
            let mut volumes = 0;
            for (shape, faces) in model.shapes.iter().zip(goals.faces) {
                let volume = shape.volume.map(|(_, strength)| {
                    volumes += 1;
                    PartVolume {
                        of: volumes - 1,
                        strength,
                        particles: Vec::new(),
                        gradient: Vec::new(),
                    }
                });
                if faces.is_empty() {
                    continue;
                }
                part.shapes.push(PartShape {
                    faces: faces
                        .iter()
                        .map(|&f| {
                            let corners = shape.faces[f];
                            let mine = owners[corners[0]] == k;
                            (corners.map(&mut place), if mine { f } else { usize::MAX })
                        })
                        .collect(),
                    pressure: shape.sign * shape.pressure / 6.0,
                    volume: volume.map(|mut v| {
                        for (at, &i) in shape.particles.iter().enumerate() {
                            if owners[i] == k {
                                v.particles.push((place(i), at));
                            }
                        }
                        v
                    }),
                });
            }
            part.fill(model, now, between, &damped);
        }
        parts
    }

    fn empty(model: &Model) -> Self {
        Self {
            ids: Vec::new(),
            own: 0,
            shown: Vec::new(),
            springs: Vec::new(),
            straightens: Vec::new(),
            angles: Vec::new(),
            planars: Vec::new(),
            shapes: Vec::new(),
            pressured: Vec::new(),
            loads: Vec::new(),
            cables: model.springs.iter().any(|s| s.tension_only),
            weights: Vec::new(),
            traits: Vec::new(),
            contacts: Vec::new(),
            near: Vec::new(),
            near_starts: Vec::new(),
            near_version: 0,
            pos: Vec::new(),
            vel: Vec::new(),
            move_sum: Vec::new(),
            weight_sum: Vec::new(),
            force: Vec::new(),
            contact: Vec::new(),
        }
    }

    /// Readies everything that goes with the particles, once all of them are known.
    fn fill(&mut self, model: &Model, now: &Now, between: &Between, damped: &[bool]) {
        let (own, all) = (self.own, self.ids.len());
        let mine = || self.ids[..own].iter().enumerate();
        self.shown = mine()
            .filter(|&(_, &i)| between.shown[i])
            .map(|(at, _)| at as u32)
            .collect();
        self.loads = mine()
            .filter(|&(_, &i)| model.load[i] != DVec3::ZERO)
            .map(|(at, &i)| (at as u32, model.load[i]))
            .collect();
        self.traits = mine()
            .map(|(_, &i)| Traits {
                fixed: model.fixed[i],
                any_fixed: model.fixed[i] != [false; 3],
                damped: damped[i],
            })
            .collect();
        let n = now.pos.len();
        self.contacts = (0..model.obstacles.len())
            .flat_map(|k| mine().map(move |(_, &i)| now.contacts[k * n + i].clone()))
            .collect();
        let mut pressured = vec![false; all];
        for g in self.shapes.iter().filter(|g| g.pressure != 0.0) {
            g.faces
                .iter()
                .flat_map(|(f, _)| f)
                .for_each(|&i| pressured[i as usize] = true);
        }
        self.pressured = (0..own as u32).filter(|&i| pressured[i as usize]).collect();
        for v in self.shapes.iter_mut().filter_map(|g| g.volume.as_mut()) {
            v.gradient = vec![DVec3::ZERO; all];
        }
        self.pos = self.ids.iter().map(|&i| now.pos[i]).collect();
        self.vel = self.ids[..own].iter().map(|&i| now.vel[i]).collect();
        self.move_sum = vec![DVec3::ZERO; all];
        self.weight_sum = vec![0.0; all];
        self.force = vec![DVec3::ZERO; if self.pressured.is_empty() { 0 } else { all }];
        self.contact = vec![false; own];
        if !self.cables {
            let mut weights = vec![0.0; all];
            for s in &self.springs {
                weights[s.a as usize] += s.strength;
                weights[s.b as usize] += s.strength;
            }
            self.add_weights(&mut weights);
            self.weights = weights;
        }
    }

    /// Adds the weights of the goals after springs and up to pressure.
    fn add_weights(&self, weights: &mut [f64]) {
        for (g, strength) in self
            .straightens
            .iter()
            .copied()
            .chain(self.angles.iter().map(|&(g, _, s)| (g, s)))
        {
            g.iter().for_each(|&i| weights[i as usize] += strength);
        }
        for (points, strength) in &self.planars {
            points.iter().for_each(|&i| weights[i as usize] += strength);
        }
        for v in self.shapes.iter().filter_map(|g| g.volume.as_ref()) {
            v.particles
                .iter()
                .for_each(|&(i, _)| weights[i as usize] += v.strength);
        }
        self.pressured
            .iter()
            .for_each(|&i| weights[i as usize] += 1.0);
    }

    /// Puts its particles back into the model's order.
    pub fn put_back(self, now: &mut Now) {
        let n = now.pos.len();
        for (at, &i) in self.ids[..self.own].iter().enumerate() {
            now.pos[i] = self.pos[at];
            now.vel[i] = self.vel[at];
        }
        if self.own > 0 {
            for (k, contacts) in self.contacts.chunks(self.own).enumerate() {
                for (&i, contact) in self.ids.iter().zip(contacts) {
                    now.contacts[k * n + i] = contact.clone();
                }
            }
        }
    }

    fn look_at_guests(&mut self, places: &[Place]) {
        for (p, &i) in self.pos[self.own..].iter_mut().zip(&self.ids[self.own..]) {
            *p = places[i].get();
        }
    }

    /// The first half of an iteration with target volumes: the shares of its faces in the volumes
    /// and of its particles in their gradients.
    pub fn measure_volumes(&mut self, iteration: usize, between: &Between) {
        self.look_at_guests(&between.places[iteration % 2]);
        let pos = &self.pos;
        for g in &mut self.shapes {
            let Some(v) = &mut g.volume else { continue };
            let whole = &between.volumes[v.of];
            let c = whole.centre.get();
            v.gradient.fill(DVec3::ZERO);
            for &(f, share) in &g.faces {
                let f = f.map(|i| i as usize);
                let [p0, p1, p2] = f.map(|i| pos[i] - c);
                let across = p1.cross(p2);
                if share != usize::MAX {
                    whole.of_faces[share].set(p0.dot(across));
                }
                v.gradient[f[0]] += across;
                v.gradient[f[1]] += p2.cross(p0);
                v.gradient[f[2]] += p0.cross(p1);
            }
            for &(i, share) in &v.particles {
                whole.squares[share].set((v.gradient[i as usize] / 6.0).length_squared());
            }
        }
    }

    /// Moves its own particles by what their goals propose.
    pub fn iterate(&mut self, model: &Model, iteration: usize, between: &Between) {
        let places = &between.places[iteration % 2];
        if between.volumes.is_empty() {
            self.look_at_guests(places);
        }
        self.move_sum.fill(DVec3::ZERO);
        if self.cables {
            self.weight_sum.fill(0.0);
        } else {
            self.weight_sum.copy_from_slice(&self.weights);
        }
        self.pull_springs();
        self.turn_joints();
        self.flatten_panels();
        self.press(between);
        if self.cables {
            let mut weights = std::mem::take(&mut self.weight_sum);
            self.add_weights(&mut weights);
            self.weight_sum = weights;
        }
        let strength = model.input.collision_strength;
        let mut checks = 0;
        if let Some(near) = &between.near {
            checks += self.keep_apart(near, places, strength, &between.listed);
        }
        for (k, o) in model.obstacles.iter().enumerate() {
            checks += self.keep_out(k, o, model.input.obstacle_clearance, strength);
        }
        for &(i, load) in &self.loads {
            self.move_sum[i as usize] += load;
            self.weight_sum[i as usize] += 1.0;
        }
        self.go(model.input.momentum, between);
        if checks > 0 {
            between.checks.0.fetch_add(checks, Relaxed);
        }
        let next = &between.places[(iteration + 1) % 2];
        for &i in &self.shown {
            next[self.ids[i as usize]].set(self.pos[i as usize]);
        }
    }

    fn pull_springs(&mut self) {
        let pos = &self.pos;
        for s in &self.springs {
            let (a, b) = (s.a as usize, s.b as usize);
            let d = pos[b] - pos[a];
            let len = d.length();
            if s.tension_only && len <= s.rest_length {
                continue;
            }
            let half = if len > 1e-300 {
                d * (0.5 * (len - s.rest_length) / len)
            } else {
                DVec3::ZERO
            };
            let pull = half * s.strength;
            self.move_sum[a] += pull;
            self.move_sum[b] -= pull;
            if self.cables {
                self.weight_sum[a] += s.strength;
                self.weight_sum[b] += s.strength;
            }
        }
    }

    /// Straighten and angle goals.
    fn turn_joints(&mut self) {
        let (pos, sum) = (&self.pos, &mut self.move_sum);
        for &(joint, strength) in &self.straightens {
            let [a, b, c] = joint.map(|i| i as usize);
            let d = (pos[a] + pos[c]) * 0.5 - pos[b];
            sum[b] += d * (2.0 / 3.0 * strength);
            sum[a] -= d * (1.0 / 3.0 * strength);
            sum[c] -= d * (1.0 / 3.0 * strength);
        }
        for &(joint, target, strength) in &self.angles {
            let at = joint.map(|i| i as usize);
            let [a, b, c] = at.map(|i| pos[i]);
            let (u, v) = (a - b, c - b);
            let (lu, lv) = (u.length(), v.length());
            if lu <= 1e-300 || lv <= 1e-300 {
                continue;
            }
            let delta = target - u.angle_between(v);
            if delta == 0.0 {
                continue;
            }
            let cross = u.cross(v);
            let axis = if cross.length() > 1e-12 * lu * lv {
                cross.normalize()
            } else {
                // Straight or folded back: bend in any plane through the segments.
                (u / lu).any_orthonormal_vector()
            };
            let na = b + DQuat::from_axis_angle(axis, -0.5 * delta) * u;
            let nc = b + DQuat::from_axis_angle(axis, 0.5 * delta) * v;
            // Keep the joint's centre of mass where it is.
            let shift = (a + c - na - nc) / 3.0;
            sum[at[0]] += (na + shift - a) * strength;
            sum[at[1]] += shift * strength;
            sum[at[2]] += (nc + shift - c) * strength;
        }
    }

    fn flatten_panels(&mut self) {
        let pos = &self.pos;
        for (points, strength) in &self.planars {
            let (c, normal) = best_fit_plane(points.iter().map(|&i| pos[i as usize]));
            for &i in points {
                self.move_sum[i as usize] -=
                    normal * ((pos[i as usize] - c).dot(normal) * strength);
            }
        }
    }

    /// Target volumes and pressure.
    fn press(&mut self, between: &Between) {
        let (pos, sum) = (&self.pos, &mut self.move_sum);
        for v in self.shapes.iter().filter_map(|g| g.volume.as_ref()) {
            let push = between.volumes[v.of].push.get();
            for &(i, _) in &v.particles {
                sum[i as usize] += v.gradient[i as usize] / 6.0 * push;
            }
        }
        if self.pressured.is_empty() {
            return;
        }
        self.force.fill(DVec3::ZERO);
        for g in self.shapes.iter().filter(|g| g.pressure != 0.0) {
            for (f, _) in &g.faces {
                let f = f.map(|i| i as usize);
                let push = (pos[f[1]] - pos[f[0]]).cross(pos[f[2]] - pos[f[0]]) * g.pressure;
                f.iter().for_each(|&i| self.force[i] += push);
            }
        }
        for &i in &self.pressured {
            sum[i as usize] += self.force[i as usize];
        }
    }

    /// Collisions between particles. Returns how many pairs were looked at, or adds them to `listed`
    /// when the particles had to be listed again.
    fn keep_apart(
        &mut self,
        near: &Near,
        places: &[Place],
        strength: f64,
        listed: &AtomicU64,
    ) -> u64 {
        let mut checks = 0;
        let grid = near.grid();
        let list = grid.version != self.near_version;
        if list {
            self.near_version = grid.version;
            listed.fetch_add(self.list_near(near, &grid, places), Relaxed);
        }
        let reach = near.reach;
        // What can't be closer, whatever the rounding.
        let clear = reach * reach * (1.0 + 1e-9);
        // Those after the particle in the order of the model that touch it: cell and push.
        let mut after: Vec<([i64; 3], DVec3)> = Vec::new();
        for at in 0..self.own {
            let (i, p) = (self.ids[at], self.pos[at]);
            for &j in &self.near[self.near_starts[at]..self.near_starts[at + 1]] {
                checks += (j > i && !list) as u64;
                let q = places[j].get();
                // From the first of the two in the order of the model to the second.
                let d = if j > i { q - p } else { p - q };
                let square = d.length_squared();
                if square >= clear {
                    continue;
                }
                let len = square.sqrt();
                if len >= reach || len <= 0.0 {
                    continue;
                }
                let push = d * (0.5 * (reach - len) / len);
                self.contact[at] = true;
                self.weight_sum[at] += strength;
                if j > i {
                    after.push((cell_of(q, reach), push));
                } else {
                    self.move_sum[at] += push * strength;
                }
            }
            // Sums are added up in the order of cells, whatever grid they were found by.
            after.sort_by_key(|(cell, _)| *cell);
            for (_, push) in after.drain(..) {
                self.move_sum[at] -= push * strength;
            }
        }
        checks
    }

    /// Lists the particles near each of its own again. Returns how many pairs that looked at.
    fn list_near(&mut self, near: &Near, grid: &Grid, places: &[Place]) -> u64 {
        let mut pairs = 0;
        self.near.clear();
        self.near_starts.clear();
        self.near_starts.push(0);
        for &i in &self.ids[..self.own] {
            pairs += near.list(grid, i, places, &mut self.near);
            self.near_starts.push(self.near.len());
        }
        pairs
    }

    /// Keeps its particles out of obstacle `k`. Returns the work that took.
    fn keep_out(&mut self, k: usize, o: &Obstacle, clearance: f64, strength: f64) -> u64 {
        let mut checks = 0;
        for (i, contact) in self.contacts[k * self.own..(k + 1) * self.own]
            .iter_mut()
            .enumerate()
        {
            // A particle known to be farther out than it has moved since needs no check.
            if contact.slack > 0.0 {
                continue;
            }
            let (target, work, free) = o.push_out(self.pos[i], clearance, &mut contact.seen);
            contact.slack = free;
            checks += work.saturating_sub(1);
            if let Some(t) = target {
                self.contact[i] = true;
                self.move_sum[i] += (t - self.pos[i]) * strength;
                self.weight_sum[i] += strength;
            }
        }
        checks
    }

    /// Moves its own particles by the weighted average of what was proposed.
    fn go(&mut self, momentum: f64, between: &Between) {
        let own = self.own;
        let (mut moved, mut stepped) = (0.0f64, 0.0f64);
        for i in 0..own {
            let weight = self.weight_sum[i];
            let mut step = if weight > 0.0 {
                self.move_sum[i] / weight
            } else {
                DVec3::ZERO
            };
            let traits = self.traits[i];
            let hold = |by: &mut DVec3| {
                for a in 0..3 {
                    if traits.fixed[a] {
                        by[a] = 0.0;
                    }
                }
            };
            if traits.any_fixed {
                hold(&mut step);
            }
            let vel = self.vel[i];
            // Particles of the stiffer goals (angles, panels, pressure, volume) drop their
            // momentum when the goals turn them back, and particles in contact drop it entirely,
            // so they settle instead of swinging (or passing through each other).
            let mut v = if self.contact[i] {
                step
            } else if traits.damped && vel.dot(step) < 0.0 {
                let s2 = step.length_squared();
                let kept = if s2 > 0.0 {
                    vel - step * (vel.dot(step) / s2)
                } else {
                    vel
                };
                kept * momentum + step
            } else {
                vel * momentum + step
            };
            self.contact[i] = false;
            if traits.any_fixed {
                hold(&mut v);
            }
            if !v.is_finite() {
                between.diverged.store(true, Relaxed);
                return;
            }
            self.vel[i] = v;
            self.pos[i] += v;
            let square = v.length_squared();
            moved = moved.max(square);
            stepped = stepped.max(step.length_squared());
            for contact in self.contacts.iter_mut().skip(i).step_by(own) {
                if contact.slack > 0.0 {
                    contact.slack -= square.sqrt();
                }
            }
        }
        between.moved.0.fetch_max(moved.to_bits(), Relaxed);
        between.stepped.0.fetch_max(stepped.to_bits(), Relaxed);
    }
}

/// The goals of one part, as their numbers in the model.
#[derive(Default)]
struct Shares {
    springs: Vec<usize>,
    straightens: Vec<usize>,
    angles: Vec<usize>,
    planars: Vec<usize>,
    /// For each shape.
    faces: Vec<Vec<usize>>,
}

impl Shares {
    fn of(model: &Model, owners: &[usize], count: usize) -> Vec<Shares> {
        let mut all: Vec<Shares> = (0..count)
            .map(|_| Shares {
                faces: vec![Vec::new(); model.shapes.len()],
                ..Shares::default()
            })
            .collect();
        // A goal goes to each part that has one of its particles, once.
        let mut give =
            |goal: usize, particles: &[usize], list: &dyn Fn(&mut Shares) -> &mut Vec<usize>| {
                for &i in particles {
                    let list = list(&mut all[owners[i]]);
                    if list.last() != Some(&goal) {
                        list.push(goal);
                    }
                }
            };
        for (k, s) in model.springs.iter().enumerate() {
            give(k, &[s.a, s.b], &|to| &mut to.springs);
        }
        for (k, g) in model.straightens.iter().enumerate() {
            give(k, &[g.a, g.b, g.c], &|to| &mut to.straightens);
        }
        for (k, g) in model.angles.iter().enumerate() {
            give(k, &[g.a, g.b, g.c], &|to| &mut to.angles);
        }
        for (k, g) in model.planars.iter().enumerate() {
            give(k, &g.points, &|to| &mut to.planars);
        }
        for (shape, g) in model.shapes.iter().enumerate() {
            for (k, f) in g.faces.iter().enumerate() {
                give(k, f, &|to| &mut to.faces[shape]);
            }
        }
        all
    }
}
