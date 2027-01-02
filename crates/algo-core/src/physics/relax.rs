//! The solver behind `form_find`, on all cores.
//!
//! The particles are divided by place into parts. Each part has the goals that hold any of its
//! own particles, in the order of the whole model, and copies of the other particles these goals
//! hold (its guests). In each iteration a part adds up what its goals propose and moves its own
//! particles; what comes out for its guests is wrong and never used, as the part they belong to
//! has all of their goals. So every particle gets the same numbers, added up in the same order, as
//! if there were one part: the shape is the same, to the last bit, for any number of parts and
//! cores.
//!
//! Between two iterations parts only show each other the particles that are guests somewhere.
//! Threads go through the parts in turns ([`turns`]), and wait for each other only until the last
//! part of a turn is done.

mod near;
mod part;
mod turns;

use std::sync::Mutex;
use std::sync::atomic::Ordering::Relaxed;
use std::sync::atomic::{AtomicBool, AtomicU64};

use glam::DVec3;

use self::near::Near;
use self::part::Part;
use self::turns::{Apart, Place, Shown, take_turns};
use super::{
    Angle, CALM_ITERATIONS, FormFindInput, MeshShape, Planar, Spring, Straighten, invalid,
};
use crate::collision::{Obstacle, Seen};
use crate::error::Result;
use crate::parallel;

/// Work (as `form_find` counts it) done before it is divided: about a millisecond, so that small
/// shapes are done by then, and what the obstacles cost is known.
const BEFORE_DIVIDING: u64 = 200_000;
/// Nanoseconds of each iteration that are worth a thread.
const WORTH_A_THREAD: usize = 2_000;
/// Parts for each thread, so that one with little to do takes parts of others.
const PARTS_EACH: usize = 3;
/// Particles that are worth a part. Smaller ones would have as many guests as particles.
const FEWEST_EACH: usize = 200;

/// What `form_find` made of its input: goals on particles.
pub(super) struct Model<'a> {
    pub springs: &'a [Spring],
    pub straightens: &'a [Straighten],
    pub angles: &'a [Angle],
    pub planars: &'a [Planar],
    pub shapes: &'a [MeshShape],
    pub obstacles: &'a [Obstacle],
    /// Pairs of particles that a spring joins.
    pub edges: &'a [[usize; 2]],
    /// Axes along which each particle is held.
    pub fixed: &'a [[bool; 3]],
    /// Constant force on each particle.
    pub load: &'a [DVec3],
    /// Work of one iteration, without what contacts take.
    pub per_iteration: u64,
    pub input: &'a FormFindInput,
}

/// How a run ended.
pub(super) struct Settled {
    pub particles: Vec<DVec3>,
    pub iterations: usize,
    pub converged: bool,
    pub max_move: f64,
    pub work: u64,
}

/// Relaxes `model` from the particles at `pos`.
pub(super) fn relax(model: &Model, pos: Vec<DVec3>) -> Result<Settled> {
    relax_on(model, pos, BEFORE_DIVIDING, |cost| {
        parallel::threads_for(cost as usize, WORTH_A_THREAD)
    })
}

/// The same, divided once `before` is done, for as many threads as `threads` says for the
/// nanoseconds that an iteration takes.
pub(super) fn relax_on(
    model: &Model,
    pos: Vec<DVec3>,
    before: u64,
    threads: impl Fn(f64) -> usize,
) -> Result<Settled> {
    let n = pos.len();
    let mut now = Now {
        vel: vec![DVec3::ZERO; n],
        contacts: vec![Contact::default(); n * model.obstacles.len()],
        pos,
    };
    let mut progress = Progress {
        iterations: 0,
        calm: 0,
        work: 0,
        max_move: f64::INFINITY,
        end: None,
    };
    if model.per_iteration < before {
        round(model, &mut now, &mut progress, 1, before);
    }
    // For one thread too: what counts as work depends on where the rounds begin, and mustn't
    // depend on the number of cores.
    if progress.end.is_none() {
        let threads = threads(costs(model, &progress).iter().sum());
        round(model, &mut now, &mut progress, threads, u64::MAX);
    }
    match progress.end.expect("the last round goes on to an end") {
        End::Diverged => Err(invalid(
            "the solver diverged (a non-finite position); lower momentum or the load/strength ratio",
        )),
        End::OverBudget => Err(invalid(format!(
            "collision checks used up the remaining work budget ({}, shared by all branches) after {} iterations; use a smaller collision_radius, a coarser model or a lower max_iterations",
            model.input.work_budget, progress.iterations
        ))),
        end => Ok(Settled {
            particles: now.pos,
            iterations: progress.iterations,
            converged: matches!(end, End::Settled),
            max_move: progress.max_move,
            work: progress.work,
        }),
    }
}

/// About how many nanoseconds of an iteration each particle takes.
fn costs(model: &Model, progress: &Progress) -> Vec<f64> {
    let n = model.fixed.len();
    let goals = model.per_iteration * progress.iterations as u64;
    let contacts = progress.work.saturating_sub(goals) as f64 / progress.iterations.max(1) as f64;
    let mut costs = vec![10.0 + 8.0 * contacts / n as f64; n];
    for s in model.springs {
        costs[s.a] += 4.0;
        costs[s.b] += 4.0;
    }
    for g in model.straightens {
        costs[g.b] += 8.0;
    }
    for g in model.angles {
        costs[g.b] += 150.0;
    }
    for g in model.planars {
        for &i in &g.points {
            costs[i] += 400.0 / g.points.len() as f64 + 10.0;
        }
    }
    for g in model.shapes {
        let each = if g.volume.is_some() { 30.0 } else { 0.0 }
            + if g.pressure != 0.0 { 10.0 } else { 0.0 };
        for f in &g.faces {
            costs[f[0]] += each;
        }
    }
    costs
}

/// The particles as they move, in the order of the model.
struct Now {
    pos: Vec<DVec3>,
    vel: Vec<DVec3>,
    /// For each obstacle, one for each particle.
    contacts: Vec<Contact>,
}

/// A particle and an obstacle.
#[derive(Clone, Default)]
struct Contact {
    /// How far the particle can move before it could touch the obstacle, or less.
    slack: f64,
    seen: Seen,
}

#[derive(Clone, Copy)]
enum End {
    Settled,
    OutOfIterations,
    Diverged,
    OverBudget,
}

struct Progress {
    iterations: usize,
    /// Iterations in a row in which next to nothing moved.
    calm: usize,
    work: u64,
    max_move: f64,
    end: Option<End>,
}

/// Goes on from `now` on `threads` threads until the run ends or `work` is done.
fn round(model: &Model, now: &mut Now, progress: &mut Progress, threads: usize, work: u64) {
    let count = if threads < 2 {
        1
    } else {
        threads * (now.pos.len() / (threads * FEWEST_EACH)).clamp(1, PARTS_EACH)
    };
    let owners = divide(model, now, progress, count);
    let between = Between::new(model, now, &owners, progress.iterations);
    let parts: Vec<Mutex<Part>> = Part::all(model, now, &owners, count, &between)
        .into_iter()
        .map(Mutex::new)
        .collect();
    let stages = if between.volumes.is_empty() { 1 } else { 2 };
    let first = progress.iterations;
    let progress = Mutex::new(progress);
    take_turns(
        threads,
        count,
        |turn, k| {
            let part = &mut *parts[k].lock().expect("no part is taken after a panic");
            let iteration = first + turn / stages;
            if turn % stages + 1 < stages {
                part.measure_volumes(iteration, &between);
            } else {
                part.iterate(model, iteration, &between);
            }
        },
        |turn| {
            if turn % stages + 1 < stages {
                between.volumes.iter().for_each(Volume::find_push);
                return true;
            }
            let progress = &mut **progress.lock().expect("only one thread is here at a time");
            between.end_iteration(model, progress);
            progress.end.is_none() && progress.work < work
        },
    );
    for part in parts {
        part.into_inner()
            .expect("a panic has gone on by now")
            .put_back(now);
    }
}

/// The part each particle belongs to: `count` of them that take about as long, each of particles
/// that lie together.
fn divide(model: &Model, now: &Now, progress: &Progress, count: usize) -> Vec<usize> {
    let mut owners = vec![0; now.pos.len()];
    if count < 2 {
        return owners;
    }
    let costs = costs(model, progress);
    let mut ids: Vec<usize> = (0..owners.len()).collect();
    let mut left = vec![(0..count, &mut ids[..])];
    while let Some((parts, ids)) = left.pop() {
        if parts.len() < 2 {
            ids.iter().for_each(|&i| owners[i] = parts.start);
            continue;
        }
        let at = |&i: &usize| now.pos[i];
        let min = ids.iter().map(at).fold(DVec3::INFINITY, DVec3::min);
        let max = ids.iter().map(at).fold(DVec3::NEG_INFINITY, DVec3::max);
        let size = (max - min).to_array();
        let axis = (0..3).fold(0, |a, b| if size[b] > size[a] { b } else { a });
        ids.sort_unstable_by(|&i, &j| {
            now.pos[i][axis]
                .total_cmp(&now.pos[j][axis])
                .then(i.cmp(&j))
        });
        let half = parts.len() / 2;
        let mut before =
            ids.iter().map(|&i| costs[i]).sum::<f64>() * half as f64 / parts.len() as f64;
        let cut = ids.iter().position(|&i| {
            before -= costs[i];
            before < 0.0
        });
        let cut = cut.unwrap_or(ids.len());
        let (low, high) = ids.split_at_mut(cut);
        left.push((parts.start..parts.start + half, low));
        left.push((parts.start + half..parts.end, high));
    }
    owners
}

/// What parts tell each other, and what is worked out between turns.
struct Between<'a> {
    /// Particles at the start of an iteration, of even ones and of odd ones: parts read the one
    /// while they write the other. Only those that `shown` names are kept up to date.
    places: [Vec<Place>; 2],
    shown: Vec<bool>,
    volumes: Vec<Volume<'a>>,
    near: Option<Near>,
    /// Of this iteration, over all parts: the square of the longest move and of the longest step,
    /// as bits, which order positive numbers as their values do.
    moved: Apart<AtomicU64>,
    stepped: Apart<AtomicU64>,
    /// Checks of contacts, and apart from them those to list particles again.
    checks: Apart<AtomicU64>,
    listed: AtomicU64,
    diverged: AtomicBool,
}

impl<'a> Between<'a> {
    fn new(model: &Model<'a>, now: &Now, owners: &[usize], iteration: usize) -> Self {
        let show_all = || {
            now.pos.iter().map(|&p| {
                let place = Place::default();
                place.set(p);
                place
            })
        };
        let places: [Vec<Place>; 2] = [show_all().collect(), show_all().collect()];
        let radius = model.input.collision_radius;
        // Each particle that a goal holds together with one of another part.
        let mut shown = vec![radius > 0.0; now.pos.len()];
        let mut show = |goal: &[usize]| {
            if goal.iter().any(|&i| owners[i] != owners[goal[0]]) {
                goal.iter().for_each(|&i| shown[i] = true);
            }
        };
        model.springs.iter().for_each(|s| show(&[s.a, s.b]));
        model
            .straightens
            .iter()
            .for_each(|g| show(&[g.a, g.b, g.c]));
        model.angles.iter().for_each(|g| show(&[g.a, g.b, g.c]));
        model.planars.iter().for_each(|g| show(&g.points));
        for g in model.shapes {
            g.faces.iter().for_each(|f| show(f));
        }
        for g in model.shapes.iter().filter(|g| g.volume.is_some()) {
            g.particles.iter().for_each(|&i| shown[i] = true);
        }
        let volumes: Vec<Volume> = model.shapes.iter().filter_map(Volume::new).collect();
        volumes
            .iter()
            .for_each(|v| v.find_centre(&places[iteration % 2]));
        let near = (radius > 0.0).then(|| Near::new(model, &places[iteration % 2]));
        Self {
            places,
            shown,
            volumes,
            near,
            moved: Apart(AtomicU64::new(0)),
            stepped: Apart(AtomicU64::new(0)),
            checks: Apart(AtomicU64::new(0)),
            listed: AtomicU64::new(0),
            diverged: AtomicBool::new(false),
        }
    }

    /// Puts together what the parts found in an iteration, and readies the next.
    fn end_iteration(&self, model: &Model, progress: &mut Progress) {
        let input = model.input;
        progress.iterations += 1;
        if self.diverged.load(Relaxed) {
            progress.end = Some(End::Diverged);
            return;
        }
        // The root of the largest square is the largest root.
        let longest = |squares: &AtomicU64| f64::from_bits(squares.swap(0, Relaxed)).sqrt();
        progress.max_move = longest(&self.moved.0);
        let max_step = longest(&self.stepped.0);
        let mut work = self.checks.0.swap(0, Relaxed) + model.per_iteration;
        if let Some(near) = &self.near {
            work += near
                .grid()
                .work_of(self.listed.swap(0, Relaxed), near.reach);
        }
        progress.work = progress.work.saturating_add(work);
        if progress.work > input.work_budget {
            progress.end = Some(End::OverBudget);
            return;
        }
        if progress.max_move < input.converge_tolerance && max_step < input.converge_tolerance {
            progress.calm += 1;
            if progress.calm >= CALM_ITERATIONS {
                progress.end = Some(End::Settled);
                return;
            }
        } else {
            progress.calm = 0;
        }
        if progress.iterations >= input.max_iterations {
            progress.end = Some(End::OutOfIterations);
            return;
        }
        let places = &self.places[progress.iterations % 2];
        self.volumes.iter().for_each(|v| v.find_centre(places));
        if let Some(near) = &self.near {
            near.moved(progress.max_move, places);
        }
    }
}

/// A target volume. Its sums run over the whole mesh, in the order of its faces and particles.
struct Volume<'a> {
    shape: &'a MeshShape,
    target: f64,
    strength: f64,
    centre: Place,
    /// Six times the volume between each face and the centre.
    of_faces: Vec<Shown>,
    /// Square of each particle's share in the gradient.
    squares: Vec<Shown>,
    /// How far along the gradient particles are to move, with the goal's weight.
    push: Shown,
}

impl<'a> Volume<'a> {
    fn new(shape: &'a MeshShape) -> Option<Self> {
        let (target, strength) = shape.volume?;
        Some(Self {
            shape,
            target,
            strength,
            centre: Place::default(),
            of_faces: shape.faces.iter().map(|_| Shown::default()).collect(),
            squares: shape.particles.iter().map(|_| Shown::default()).collect(),
            push: Shown::default(),
        })
    }

    /// Volumes are measured from the mesh's own centre, so they stay exact far from the origin;
    /// the gradient of a closed mesh's volume does not depend on the point used.
    fn find_centre(&self, places: &[Place]) {
        let faces = &self.shape.faces;
        let sum: DVec3 = faces.iter().flatten().map(|&i| places[i].get()).sum();
        self.centre.set(sum / (3 * faces.len()) as f64);
    }

    /// From the shares of all faces and particles.
    fn find_push(&self) {
        let mut volume = 0.0;
        for v in &self.of_faces {
            volume += v.get();
        }
        volume /= 6.0;
        let norm: f64 = self.squares.iter().map(Shown::get).sum();
        let lambda = if norm > 0.0 {
            (self.target - volume) / norm
        } else {
            0.0
        };
        self.push.set(lambda * self.strength);
    }
}
