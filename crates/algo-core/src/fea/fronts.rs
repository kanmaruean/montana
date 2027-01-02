//! Solving the stiffness equations of large trusses and frames: a multifrontal Cholesky
//! factorisation.
//!
//! A joint is only coupled to the joints its members lead to, so nearly all of the stiffness
//! matrix is zero. How much of its factor is depends on the order in which the joints are solved
//! for. [`by_halves`] finds a few joints that part the structure in two, and then does the same with
//! each half: the halves don't depend on each other, and what couples them comes last.
//!
//! Every set of joints found that way is a front: a small dense matrix of its own unknowns and the
//! later ones they are coupled to. Once its own unknowns are solved for, what is left is added to
//! the front that the next of the later ones belongs to. So all the work is on dense matrices, and
//! fronts that don't depend on each other are solved side by side. What comes out is the same on
//! any number of cores.

use std::collections::HashMap;
use std::ops::Range;

use glam::DVec3;

use crate::{parallel, stop};

/// Most numbers that the factor, and the fronts held beside it, may take (about 1.2 GB).
pub(crate) const MOST_NUMBERS: usize = 150_000_000;
/// Joints that aren't parted any further.
const FEW: usize = 16;
/// Columns solved for before those after them are brought up to date.
const PANEL: usize = 64;
/// Rows of a panel worked on together, so that they stay in the processor's cache.
const TILE: usize = 256;
/// Multiplications worth a thread of their own.
const WORK_EACH: usize = 4_000_000;
/// Most multiplications to find out in the order given what is loose.
const MOST_WORK_TO_TELL: usize = 30_000_000_000;
/// In place of an unknown, for a direction that can't move.
const HELD: u32 = u32::MAX;

/// The stiffness matrix of a truss or a frame, whose nodes can move in `N` directions each: along
/// the three axes, and in a frame around them too.
pub(crate) struct Stiffness<'a, const N: usize> {
    pub nodes: &'a [DVec3],
    /// Pairs of nodes, no pair twice.
    pub members: &'a [[usize; 2]],
    /// What a member couples its two nodes by, called with the member, which of its nodes (0 or 1)
    /// moves, the direction of the other node and the direction of the one that moves.
    pub coupling: &'a (dyn Fn(usize, usize, usize, usize) -> f64 + Sync),
    /// What holds each node itself: its members, and a spring along a direction they leave free.
    pub blocks: &'a [[[f64; N]; N]],
    /// Directions that can't move, `N` for each node.
    pub restrained: &'a [bool],
    /// All nodes, in the order that decides which direction is told to be loose.
    pub told_by: &'a [u32],
}

/// Why there is no factor.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum Trouble {
    /// It would take more than [`MOST_NUMBERS`].
    TooLarge,
    /// Something can move freely, first found in this direction (`N` for each node).
    Loose(usize),
}

/// The neighbours of every node, and the members that lead to them.
struct Neighbours {
    /// Where the neighbours of each node begin.
    begin: Vec<usize>,
    links: Vec<(u32, u32)>,
}

impl Neighbours {
    fn new(n_nodes: usize, members: &[[usize; 2]]) -> Self {
        let mut begin = vec![0; n_nodes + 1];
        for &[a, b] in members {
            begin[a + 1] += 1;
            begin[b + 1] += 1;
        }
        for n in 0..n_nodes {
            begin[n + 1] += begin[n];
        }
        let mut next = begin.clone();
        let mut links = vec![(0, 0); 2 * members.len()];
        for (mi, &[a, b]) in members.iter().enumerate() {
            for (from, to) in [(a, b), (b, a)] {
                links[next[from]] = (to as u32, mi as u32);
                next[from] += 1;
            }
        }
        Self { begin, links }
    }

    fn of(&self, node: usize) -> &[(u32, u32)] {
        &self.links[self.begin[node]..self.begin[node + 1]]
    }
}

/// A way to part nodes in two: sorted along `axis`, `cut` of them come before it.
#[derive(Clone, Copy)]
struct Parting {
    /// Nodes on one side with a neighbour on the other, which couple the two.
    between: i64,
    /// Nodes that one side has more than the other.
    uneven: usize,
    axis: usize,
    cut: usize,
    /// Whether the nodes between are taken from behind the cut.
    from_behind: bool,
}

/// All nodes in sets, in an order to solve for them: whatever lies on either side of a set comes
/// before it.
fn by_halves(nodes: &[DVec3], near: &Neighbours) -> Vec<Vec<u32>> {
    const OUTSIDE: u32 = u32::MAX;
    let mut sets = Vec::new();
    // Where each of the nodes looked at stands in their order along an axis.
    let mut place = vec![OUTSIDE; nodes.len()];
    let sort = |part: &mut [u32], place: &mut [u32], axis: usize| {
        part.sort_unstable_by(|&a, &b| {
            let (p, q) = (nodes[a as usize][axis], nodes[b as usize][axis]);
            p.total_cmp(&q).then(a.cmp(&b))
        });
        for (k, &n) in part.iter().enumerate() {
            place[n as usize] = k as u32;
        }
    };
    let places = |n: u32, place: &[u32]| {
        let near = near.of(n as usize).iter();
        near.map(|&(m, _)| place[m as usize])
            .filter(|&at| at != OUTSIDE)
            .collect::<Vec<_>>()
    };
    let mut todo = vec![((0..nodes.len() as u32).collect::<Vec<_>>(), false)];
    while let Some((mut part, parted)) = todo.pop() {
        stop::check();
        let count = part.len();
        if parted || count <= FEW {
            if count > 0 {
                sets.push(part);
            }
            continue;
        }
        let mut best: Option<Parting> = None;
        for axis in 0..3 {
            sort(&mut part, &mut place, axis);
            // By how much the nodes that couple the sides change from one cut to the next, taken
            // from before the cut and from behind it.
            let mut change = vec![[0i64; 2]; count + 1];
            for (k, &n) in part.iter().enumerate() {
                let (mut lo, mut hi) = (k, k);
                for at in places(n, &place) {
                    lo = lo.min(at as usize);
                    hi = hi.max(at as usize);
                }
                change[k + 1][0] += 1;
                change[hi + 1][0] -= 1;
                change[lo + 1][1] += 1;
                change[k + 1][1] -= 1;
            }
            let mut between = [0; 2];
            for (cut, step) in change.iter().enumerate() {
                between = [between[0] + step[0], between[1] + step[1]];
                if (3 * count / 10..=7 * count / 10).contains(&cut) {
                    for from_behind in [false, true] {
                        let between = between[usize::from(from_behind)];
                        let uneven = (2 * cut).abs_diff(count);
                        if best.is_none_or(|b| (between, uneven) < (b.between, b.uneven)) {
                            best = Some(Parting {
                                between,
                                uneven,
                                axis,
                                cut,
                                from_behind,
                            });
                        }
                    }
                }
            }
        }
        let best = best.expect("there is a cut near the middle");
        sort(&mut part, &mut place, best.axis);
        let (mut before, mut behind, mut between) = (Vec::new(), Vec::new(), Vec::new());
        for (k, &n) in part.iter().enumerate() {
            let is_behind = k >= best.cut;
            if is_behind == best.from_behind
                && places(n, &place)
                    .iter()
                    .any(|&at| (at as usize >= best.cut) != is_behind)
            {
                between.push(n);
            } else if is_behind {
                behind.push(n);
            } else {
                before.push(n);
            }
        }
        for &n in &part {
            place[n as usize] = OUTSIDE;
        }
        todo.extend([(between, true), (behind, false), (before, false)]);
    }
    sets
}

/// A dense part of the matrix (see the module docs).
struct Front {
    /// The unknowns solved for here.
    own: Range<usize>,
    /// Later unknowns that they are coupled to, in order.
    later: Vec<u32>,
    /// Fronts whose first later unknown is one of this front's own.
    from: Vec<u32>,
    /// The front that what is left goes to.
    to: Option<usize>,
}

impl Front {
    fn size(&self) -> usize {
        self.own.len() + self.later.len()
    }

    /// Multiplications it takes to solve for the front's own unknowns, about.
    fn work(&self) -> usize {
        let (own, all) = (self.own.len(), self.size());
        own * (all * all - all * own + own * own / 3) / 2
    }

    /// The row of an unknown, its own or a later one.
    fn row(&self, unknown: u32) -> usize {
        if (unknown as usize) < self.own.end {
            return unknown as usize - self.own.start;
        }
        let later = self.later.binary_search(&unknown);
        self.own.len() + later.expect("fronts have all unknowns they are coupled to")
    }
}

/// The fronts of a matrix, in an order to solve them in.
struct Plan<'a, const N: usize> {
    matrix: &'a Stiffness<'a, N>,
    near: &'a Neighbours,
    /// Every free direction, in the order solved for.
    free: Vec<u32>,
    /// The unknown of every direction, [`HELD`] for those that can't move.
    unknown: Vec<u32>,
    fronts: Vec<Front>,
}

impl<'a, const N: usize> Plan<'a, N> {
    fn new(
        matrix: &'a Stiffness<'a, N>,
        near: &'a Neighbours,
        sets: &[Vec<u32>],
    ) -> Result<Self, Trouble> {
        let mut plan = Self {
            matrix,
            near,
            free: Vec::new(),
            unknown: vec![HELD; matrix.restrained.len()],
            fronts: Vec::with_capacity(sets.len()),
        };
        let mut front_of = Vec::new();
        for set in sets {
            let start = plan.free.len();
            for g in set.iter().flat_map(|&n| N as u32 * n..N as u32 * (n + 1)) {
                if !matrix.restrained[g as usize] {
                    plan.unknown[g as usize] = plan.free.len() as u32;
                    plan.free.push(g);
                    front_of.push(plan.fronts.len());
                }
            }
            if plan.free.len() > start {
                let own = start..plan.free.len();
                plan.fronts.push(Front {
                    own,
                    later: Vec::new(),
                    from: Vec::new(),
                    to: None,
                });
            }
        }
        let mut found_by = vec![usize::MAX; plan.free.len()];
        // Numbers in the factor, and in what is left of the fronts until the next one takes it.
        // Above the diagonal nothing is written, which systems give no memory for.
        let (mut solved, mut held) = (0, 0);
        for f in 0..plan.fronts.len() {
            stop::check();
            let front = &plan.fronts[f];
            let mut later = Vec::new();
            let mut add = |u: u32| {
                if u != HELD && u as usize >= front.own.end && found_by[u as usize] != f {
                    found_by[u as usize] = f;
                    later.push(u);
                }
            };
            let mut before = usize::MAX;
            for g in &plan.free[front.own.clone()] {
                let node = *g as usize / N;
                if node != before {
                    for &(other, _) in plan.near.of(node) {
                        (0..N).for_each(|a| add(plan.unknown[N * other as usize + a]));
                    }
                    before = node;
                }
            }
            for &g in &front.from {
                plan.fronts[g as usize].later.iter().for_each(|&u| add(u));
            }
            later.sort_unstable();
            solved += front.own.len() * (front.own.len() / 2 + later.len());
            held += later.len().pow(2) / 2;
            if solved + held > MOST_NUMBERS {
                return Err(Trouble::TooLarge);
            }
            for &g in &front.from {
                held -= plan.fronts[g as usize].later.len().pow(2) / 2;
            }
            let to = later.first().map(|&u| front_of[u as usize]);
            if let Some(to) = to {
                plan.fronts[to].from.push(f as u32);
            }
            (plan.fronts[f].later, plan.fronts[f].to) = (later, to);
        }
        Ok(plan)
    }

    /// Solves for a front's own unknowns, with what is `left` of the fronts that go to it: their
    /// columns of the factor, and what is left of the matrix for the later ones.
    fn solve(
        &self,
        f: usize,
        left: &[Vec<f64>],
        loose: f64,
    ) -> Result<(Vec<f64>, Vec<f64>), Trouble> {
        let front = &self.fronts[f];
        let (own, all) = (front.own.len(), front.size());
        let rest = all - own;
        let mut columns = vec![0.0; own * all];
        let mut after = vec![0.0; rest * rest];

        for (c, column) in columns.chunks_exact_mut(all).enumerate() {
            let (node, a) = self.place(front.own.start + c);
            let mut add = |other: usize, b: usize, k: f64| {
                let u = self.unknown[N * other + b];
                if u != HELD && u as usize >= front.own.start + c {
                    column[front.row(u)] += k;
                }
            };
            for (b, row) in self.matrix.blocks[node].iter().enumerate() {
                add(node, b, row[a]);
            }
            for &(other, member) in self.near.of(node) {
                let member = member as usize;
                let end = usize::from(self.matrix.members[member][0] != node);
                for b in 0..N {
                    let k = (self.matrix.coupling)(member, end, b, a);
                    add(other as usize, b, k);
                }
            }
        }
        for (&g, left) in front.from.iter().zip(left) {
            let rows: Vec<usize> = self.fronts[g as usize]
                .later
                .iter()
                .map(|&u| front.row(u))
                .collect();
            for (j, values) in left.chunks_exact(rows.len()).enumerate() {
                let (into, skipped) = if rows[j] < own {
                    (&mut columns[rows[j] * all..][..all], 0)
                } else {
                    (&mut after[(rows[j] - own) * rest..][..rest], own)
                };
                for (&row, value) in rows[j..].iter().zip(&values[j..]) {
                    into[row - skipped] += value;
                }
            }
        }

        for begin in (0..own).step_by(PANEL) {
            let end = (begin + PANEL).min(own);
            for c in begin..end {
                let (done, todo) = columns.split_at_mut(c * all);
                let column = &mut todo[..all];
                take_off(column, c..c + 1, 0, &done[begin * all..], all);
                let pivot = column[c];
                if pivot.is_nan() || pivot <= loose {
                    return Err(Trouble::Loose(self.free[front.own.start + c] as usize));
                }
                let pivot = pivot.sqrt();
                column[c] = pivot;
                column[c + 1..].iter_mut().for_each(|v| *v /= pivot);
            }
            let (done, todo) = columns.split_at_mut(end * all);
            let panel = &done[begin * all..];
            let work = |columns: usize| columns * (all - end) * (end - begin) / 2;
            let threads = parallel::threads_for(work(own - end), WORK_EACH);
            parallel::fill(todo, all, threads, |part, values| {
                take_off(values, part.start + end..part.end + end, 0, panel, all);
            });
            let threads = parallel::threads_for(work(rest), WORK_EACH);
            if rest > 0 {
                parallel::fill(&mut after, rest, threads, |part, values| {
                    take_off(values, part.start + own..part.end + own, own, panel, all);
                });
            }
        }
        Ok((columns, after))
    }

    /// The node of an unknown, and which of its directions it is.
    fn place(&self, unknown: usize) -> (usize, usize) {
        let g = self.free[unknown] as usize;
        (g / N, g % N)
    }

    /// Solves `fronts` one after the other. What is left of fronts solved before comes from `left`,
    /// and what nothing has taken yet is put there.
    fn solve_some(
        &self,
        fronts: &[usize],
        left: &mut Left,
        loose: f64,
    ) -> Result<Vec<(usize, Vec<f64>)>, Trouble> {
        let solve = |&f: &usize| {
            let from = self.fronts[f].from.iter();
            let from: Vec<_> = from
                .map(|g| left.remove(g).expect("fronts are solved in order"))
                .collect();
            let (columns, after) = self.solve(f, &from, loose)?;
            left.insert(f as u32, after);
            Ok((f, columns))
        };
        fronts.iter().map(solve).collect()
    }

    /// The columns of the factor, by front. Nothing may be as soft as `loose`.
    fn factor(&self, loose: f64) -> Result<Vec<Vec<f64>>, Trouble> {
        // Branches of fronts that make up a small share of the work each are solved side by side,
        // and then the fronts they lead to one by one, each on all cores.
        let count = self.fronts.len();
        let total = self.work();
        let mut work: Vec<usize> = self.fronts.iter().map(Front::work).collect();
        for f in 0..count {
            if let Some(to) = self.fronts[f].to {
                work[to] += work[f];
            }
        }
        let share = (total / 48).max(WORK_EACH / 4);
        let mut branches: Vec<Vec<usize>> = Vec::new();
        let mut branch = vec![None; count];
        for f in (0..count).rev() {
            branch[f] = self.fronts[f].to.and_then(|to| branch[to]);
            if branch[f].is_none() && work[f] <= share {
                branch[f] = Some(branches.len());
                branches.push(Vec::new());
            }
        }
        let mut trunk = Vec::new();
        for (f, branch) in branch.into_iter().enumerate() {
            let fronts = branch.map_or(&mut trunk, |b: usize| &mut branches[b]);
            fronts.push(f);
        }

        let threads = parallel::threads_for(total, WORK_EACH);
        let solved = parallel::map(&branches, threads, |branch| {
            let mut left = Left::new();
            self.solve_some(branch, &mut left, loose)
                .map(|columns| (columns, left))
        });
        let mut columns = vec![Vec::new(); count];
        let mut left = Left::new();
        let mut loose_at = None;
        for branch in solved {
            match branch {
                Ok((solved, rest)) => {
                    left.extend(rest);
                    solved.into_iter().for_each(|(f, c)| columns[f] = c);
                }
                Err(Trouble::Loose(g)) => {
                    let first = loose_at.unwrap_or(HELD).min(self.unknown[g]);
                    loose_at = Some(first);
                }
                Err(trouble) => return Err(trouble),
            }
        }
        // The first unknown that is loose tells. One before it may be so too, in a front that
        // other branches lead to.
        if let Some(first) = loose_at {
            trunk.retain(|&f| self.fronts[f].own.start < first as usize);
        }
        for (f, c) in self.solve_some(&trunk, &mut left, loose)? {
            columns[f] = c;
        }
        match loose_at {
            Some(first) => Err(Trouble::Loose(self.free[first as usize] as usize)),
            None => Ok(columns),
        }
    }

    fn work(&self) -> usize {
        self.fronts.iter().map(Front::work).sum()
    }

    /// Whether something in the structure is nearly as soft as `loose`. A few rounds of pushing it with
    /// its own moves bring out the softest way it has, and nothing is softer in any other order.
    fn may_be_loose(&self, factor: &[Vec<f64>], loose: f64) -> bool {
        let length = |v: &[f64]| v.iter().map(|x| x * x).sum::<f64>().sqrt();
        let mut push: Vec<f64> = (0..self.unknown.len())
            .map(|g| if g * g % 7 < 3 { 1.0 } else { -0.6 })
            .collect();
        let mut softness = 0.0;
        for _ in 0..3 {
            let size = length(&push);
            if size == 0.0 {
                return false;
            }
            push.iter_mut().for_each(|v| *v /= size);
            push = self.moves(factor, &push);
            softness = length(&push);
        }
        softness.is_nan() || softness * loose > 0.1
    }

    /// How far every direction moves under each of `forces`.
    fn all_moves(&self, factor: &[Vec<f64>], forces: &[&[f64]]) -> Vec<Vec<f64>> {
        let numbers: usize = factor.iter().map(Vec::len).sum();
        let threads = parallel::threads_for(2 * numbers * forces.len(), WORK_EACH);
        parallel::map(forces, threads, |force| self.moves(factor, force))
    }

    /// How far every direction moves under `force`.
    fn moves(&self, factor: &[Vec<f64>], force: &[f64]) -> Vec<f64> {
        let mut x: Vec<f64> = self.free.iter().map(|&g| force[g as usize]).collect();
        for (front, columns) in self.fronts.iter().zip(factor) {
            stop::check();
            let (own, all) = (front.own.len(), front.size());
            for (c, column) in columns.chunks_exact(all).enumerate() {
                let u = front.own.start + c;
                x[u] /= column[c];
                let moved = x[u];
                for (v, k) in x[u + 1..front.own.end].iter_mut().zip(&column[c + 1..own]) {
                    *v -= k * moved;
                }
                for (&later, k) in front.later.iter().zip(&column[own..]) {
                    x[later as usize] -= k * moved;
                }
            }
        }
        for (front, columns) in self.fronts.iter().zip(factor).rev() {
            stop::check();
            let (own, all) = (front.own.len(), front.size());
            for (c, column) in columns.chunks_exact(all).enumerate().rev() {
                let u = front.own.start + c;
                let mut v = x[u];
                for (moved, k) in x[u + 1..front.own.end].iter().zip(&column[c + 1..own]) {
                    v -= k * moved;
                }
                for (&later, k) in front.later.iter().zip(&column[own..]) {
                    v -= k * x[later as usize];
                }
                x[u] = v / column[c];
            }
        }
        let mut moves = vec![0.0; force.len()];
        for (&g, v) in self.free.iter().zip(x) {
            moves[g as usize] = v;
        }
        moves
    }
}

/// What is left of the matrix for the later unknowns of each front, until it is added to another.
type Left = HashMap<u32, Vec<f64>>;

/// Takes what the solved columns of `panel` account for off others of their front, `columns`.
/// These lack the first `skipped` rows, those of `panel` are whole, with `all` rows. Only what is
/// on and below the diagonal is brought up to date.
fn take_off(values: &mut [f64], columns: Range<usize>, skipped: usize, panel: &[f64], all: usize) {
    for top in (columns.start..all).step_by(TILE) {
        let bottom = (top + TILE).min(all);
        for (c, column) in columns.clone().zip(values.chunks_exact_mut(all - skipped)) {
            let rows = top.max(c)..bottom;
            if rows.is_empty() {
                break;
            }
            let into = &mut column[rows.start - skipped..rows.end - skipped];
            let eights = panel.chunks_exact(8 * all);
            for solved in eights.remainder().chunks_exact(all) {
                let k = solved[c];
                for (v, s) in into.iter_mut().zip(&solved[rows.clone()]) {
                    *v -= k * s;
                }
            }
            for solved in eights {
                let k: [f64; 8] = std::array::from_fn(|i| solved[i * all + c]);
                let s: [&[f64]; 8] =
                    std::array::from_fn(|i| &solved[i * all..][rows.clone()][..into.len()]);
                for (r, v) in into.iter_mut().enumerate() {
                    *v -= k[0] * s[0][r]
                        + k[1] * s[1][r]
                        + k[2] * s[2][r]
                        + k[3] * s[3][r]
                        + k[4] * s[4][r]
                        + k[5] * s[5][r]
                        + k[6] * s[6][r]
                        + k[7] * s[7][r];
                }
            }
        }
    }
}

impl<const N: usize> Stiffness<'_, N> {
    /// How far every direction moves under each of `forces`, or what keeps that from being known.
    /// Loose is the first direction, in the order of `told_by`, that a stiffness of `loose` or
    /// less holds while those before it can follow and those after it can't move.
    pub fn solve(&self, forces: &[&[f64]], loose: f64) -> Result<Vec<Vec<f64>>, Trouble> {
        let near = Neighbours::new(self.nodes.len(), self.members);
        let plan = Plan::new(self, &near, &by_halves(self.nodes, &near))?;
        let found = plan.factor(loose);
        if let Ok(factor) = &found
            && !plan.may_be_loose(factor, loose)
        {
            return Ok(plan.all_moves(factor, forces));
        }
        // Which direction is found to be loose, and whether any is in a structure that hardly
        // holds, depends on the order. The order given decides, so that the answer doesn't change
        // with the way a structure is parted, unless that takes too long.
        let sets: Vec<_> = self.told_by.chunks(FEW).map(<[u32]>::to_vec).collect();
        let in_order = Plan::new(self, &near, &sets);
        match in_order
            .ok()
            .filter(|plan| plan.work() <= MOST_WORK_TO_TELL)
        {
            Some(in_order) => {
                drop(found);
                Ok(in_order.all_moves(&in_order.factor(loose)?, forces))
            }
            None => Ok(plan.all_moves(&found?, forces)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::random::Rng;

    /// A truss as the solver sees it.
    struct Truss {
        nodes: Vec<DVec3>,
        members: Vec<[usize; 2]>,
        member_k: Vec<(DVec3, f64, f64)>,
        blocks: Vec<[[f64; 3]; 3]>,
        restrained: Vec<bool>,
        numbers: Vec<u32>,
    }

    impl Truss {
        /// Every node `held` along all axes or along none.
        fn new(nodes: Vec<DVec3>, members: Vec<[usize; 2]>, held: impl Fn(DVec3) -> bool) -> Self {
            let mut blocks = vec![[[0.0; 3]; 3]; nodes.len()];
            let mut member_k = Vec::new();
            for &[a, b] in &members {
                let length = nodes[a].distance(nodes[b]);
                let (dir, k) = ((nodes[b] - nodes[a]) / length, 3.0 / length);
                member_k.push((dir, k, length));
                for (i, j) in (0..9).map(|n| (n / 3, n % 3)) {
                    blocks[a][i][j] += k * dir[i] * dir[j];
                    blocks[b][i][j] += k * dir[i] * dir[j];
                }
            }
            let restrained = nodes.iter().flat_map(|&p| [held(p); 3]).collect();
            let numbers = (0..nodes.len() as u32).collect();
            Self {
                nodes,
                members,
                member_k,
                blocks,
                restrained,
                numbers,
            }
        }

        /// A box of `size` cells of 1 with all their diagonals, standing on its lowest nodes. The
        /// nodes are moved a little, and numbered in no order.
        fn lattice(size: [usize; 3]) -> Self {
            let mut rng = Rng::new(7);
            let at = |k: usize| {
                [
                    k % (size[0] + 1),
                    k / (size[0] + 1) % (size[1] + 1),
                    k / (size[0] + 1) / (size[1] + 1),
                ]
            };
            let count = size.iter().map(|s| s + 1).product();
            let mut number: Vec<usize> = (0..count).collect();
            rng.shuffle(&mut number);
            let mut nodes = vec![DVec3::ZERO; count];
            let mut members = Vec::new();
            for a in 0..count {
                let moved = rng.in_box(DVec3::ZERO, DVec3::new(0.2, 0.2, 0.0));
                nodes[number[a]] = DVec3::from_array(at(a).map(|c| c as f64)) + moved;
                for b in a + 1..count {
                    let (p, q) = (at(a), at(b));
                    if (0..3).all(|i| p[i].abs_diff(q[i]) <= 1) {
                        members.push([number[a], number[b]]);
                    }
                }
            }
            Self::new(nodes, members, |p| p.z == 0.0)
        }

        fn coupling(&self) -> impl Fn(usize, usize, usize, usize) -> f64 + Sync + '_ {
            |member, _, b, a| {
                let (dir, k, _) = self.member_k[member];
                -k * dir[b] * dir[a]
            }
        }

        fn stiffness<'a>(
            &'a self,
            coupling: &'a (dyn Fn(usize, usize, usize, usize) -> f64 + Sync),
        ) -> Stiffness<'a, 3> {
            Stiffness {
                nodes: &self.nodes,
                members: &self.members,
                coupling,
                blocks: &self.blocks,
                restrained: &self.restrained,
                told_by: &self.numbers,
            }
        }

        fn solve(&self, force: &[f64]) -> Result<Vec<f64>, Trouble> {
            let moves = self.stiffness(&self.coupling()).solve(&[force], 1e-9)?;
            Ok(moves.into_iter().next().unwrap())
        }

        /// The force it takes to move every direction by `moves`.
        fn force(&self, moves: &[f64]) -> Vec<f64> {
            let mut force = vec![0.0; moves.len()];
            for (&[a, b], &(dir, k, _)) in self.members.iter().zip(&self.member_k) {
                let at = |n: usize| DVec3::from_slice(&moves[3 * n..]);
                let pull = dir * (k * (at(b) - at(a)).dot(dir));
                for i in 0..3 {
                    force[3 * a + i] -= pull[i];
                    force[3 * b + i] += pull[i];
                }
            }
            force
        }
    }

    #[test]
    fn moves_come_back_from_the_forces_they_take() {
        for size in [[1, 1, 1], [2, 1, 9], [4, 5, 4], [9, 9, 1], [1, 1, 60]] {
            let truss = Truss::lattice(size);
            let mut rng = Rng::new(3);
            let held = truss.restrained.iter();
            let moves: Vec<f64> = held
                .map(|&held| if held { 0.0 } else { rng.next_f64() - 0.5 })
                .collect();
            let found = truss.solve(&truss.force(&moves)).unwrap();
            let off = moves
                .iter()
                .zip(&found)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0, f64::max);
            assert!(off < 1e-9, "{size:?}: off by {off:e}");
        }
    }

    #[test]
    fn all_cores_give_what_one_does_to_the_last_bit() {
        let truss = Truss::lattice([11, 11, 11]);
        let near = Neighbours::new(truss.nodes.len(), &truss.members);
        let coupling = truss.coupling();
        let matrix = truss.stiffness(&coupling);
        let plan = Plan::new(&matrix, &near, &by_halves(&truss.nodes, &near)).unwrap();
        assert!(plan.work() > 40 * WORK_EACH, "shared out: {}", plan.work());
        let factor = |cores| parallel::with_cores(cores, || plan.factor(1e-9).unwrap());
        let one = factor(1);
        assert!(one == factor(4) && one == factor(3));
    }

    #[test]
    fn halves_come_before_what_couples_them() {
        let truss = Truss::lattice([6, 5, 4]);
        let near = Neighbours::new(truss.nodes.len(), &truss.members);
        let sets = by_halves(&truss.nodes, &near);
        let mut all = sets.concat();
        all.sort_unstable();
        assert!(
            all.into_iter().eq(0..truss.nodes.len() as u32),
            "every node once"
        );
        let coupling = truss.coupling();
        let matrix = truss.stiffness(&coupling);
        let halves = Plan::new(&matrix, &near, &sets).unwrap().work();
        let numbers: Vec<_> = (0..truss.nodes.len() as u32).map(|n| vec![n]).collect();
        let by_number = Plan::new(&matrix, &near, &numbers).unwrap().work();
        assert!(
            3 * halves < by_number,
            "{halves} by halves, {by_number} by number"
        );
    }

    #[test]
    fn what_is_loose_is_found_by_number() {
        // Two nodes hang on one member each. The lower number is told.
        let mut truss = Truss::lattice([3, 3, 3]);
        let free: Vec<usize> = (0..truss.nodes.len())
            .filter(|&n| !truss.restrained[3 * n])
            .collect();
        for &n in &[free[20], free[5]] {
            let mut seen = false;
            truss
                .members
                .retain(|m| !m.contains(&n) || !std::mem::replace(&mut seen, true));
        }
        let truss = Truss::new(truss.nodes, truss.members, |p| p.z == 0.0);
        let force = vec![0.0; truss.restrained.len()];
        let found = truss.solve(&force).unwrap_err();
        let Trouble::Loose(g) = found else {
            panic!("{found:?}")
        };
        assert_eq!(g / 3, free[5]);
        // With the corner at the origin held and the one on z not moved, the others can turn about z.
        let nodes = vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::Z];
        let members = vec![[0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3]];
        let truss = Truss::new(nodes, members, |p| p == DVec3::ZERO);
        let found = truss.solve(&[0.0; 12]);
        assert_eq!(found, Err(Trouble::Loose(6)));
    }

    #[test]
    fn a_truss_that_takes_too_much_memory_is_refused() {
        // Members between any two nodes: no few nodes part them.
        let count = 16_000;
        let mut rng = Rng::new(1);
        let nodes: Vec<DVec3> = (0..count)
            .map(|_| rng.in_box(DVec3::ZERO, DVec3::ONE))
            .collect();
        let links = (0..5 * count).map(|k| [k % count, rng.below(count as u64) as usize]);
        let members: Vec<_> = links.filter(|[a, b]| a != b).collect();
        let truss = Truss::new(nodes, members, |_| false);
        let force = vec![0.0; 3 * count];
        assert_eq!(truss.solve(&force), Err(Trouble::TooLarge));
    }
}
