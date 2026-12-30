//! Where things go: columns by the way the signals run, and one under another in each column.
//! The same is done for the devices of a group and for the groups among themselves. All sizes are
//! in steps of the diagram's grid, y down.

/// A device or a group to place.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Item {
    pub width: i32,
    pub height: i32,
    /// Room its cables take before they may turn.
    pub left: i32,
    pub right: i32,
    /// Made as wide as the widest of its column.
    pub stretch: bool,
}

/// A cable from one item to another.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Link {
    pub from: Tip,
    pub to: Tip,
    /// Drawn as a line. One that ends in words says who feeds whom, but needs no room.
    pub line: bool,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Tip {
    pub item: usize,
    /// How far below the item's top it is.
    pub y: i32,
    /// On its right side, not its left.
    pub right: bool,
}

/// How things are spaced.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct Room {
    /// Between items one under another.
    pub below: i32,
    /// How much of the room that all cables beside a column could need is kept free, in tenths.
    pub tracks: i32,
    pub untangle: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub(super) struct Arranged {
    /// The upper left corner of each item.
    pub at: Vec<(i32, i32)>,
    pub width: Vec<i32>,
    pub size: (i32, i32),
}

/// Room beside a column comes in these numbers of tracks, and beyond them in lots of 32, so that one
/// cable more seldom moves what is there.
const LOTS: [i32; 9] = [4, 8, 12, 18, 26, 38, 54, 74, 96];

fn lot(tracks: i32) -> i32 {
    LOTS.into_iter().find(|l| *l > tracks).unwrap_or(tracks / 32 * 32 + 32)
}

/// `loose` are ends, as item and right side, of cables that go to something else than these items.
pub(super) fn arrange(items: &[Item], links: &[Link], loose: &[(usize, bool)], room: Room) -> Arranged {
    let column = columns(items.len(), links);
    let count = column.iter().max().map_or(0, |c| c + 1);
    let mut order: Vec<Vec<usize>> = vec![Vec::new(); count];
    for (i, &c) in column.iter().enumerate() {
        order[c].push(i);
    }
    let mut y = levels(items, links, &column, &order, room);
    if room.untangle {
        y = untangled(items, links, &column, order.clone(), y, room);
    }

    // Tracks for the cables that turn beside each column: before the first, then after each.
    let mut need = vec![0; count + 1];
    let level = |l: &Link| y[l.from.item] + l.from.y == y[l.to.item] + l.to.y;
    let beside = |t: Tip| column[t.item] + usize::from(t.right);
    let lines = || links.iter().filter(|l| l.line);
    for l in lines() {
        let (a, b) = (beside(l.from), beside(l.to));
        if a != b {
            need[a] += 1;
            need[b] += 1;
        } else if !level(l) {
            need[a] += 1;
        }
    }
    for &(item, right) in loose {
        need[column[item] + usize::from(right)] += 1;
    }
    let tracks = |k: usize| {
        match k {
            // Cables from outside come straight in, so the ends need no room.
            0 if !lines().any(|l| beside(l.from) == 0 || beside(l.to) == 0) => 0,
            k if k == count && !links.iter().any(|l| beside(l.from) == k || beside(l.to) == k) => 0,
            _ => lot((need[k] * room.tracks + 9) / 10),
        }
    };

    let (mut at, mut width) = (vec![(0, 0); items.len()], vec![0; items.len()]);
    let mut x = 0;
    for (c, of) in order_of(&column, &y, count).into_iter().enumerate() {
        x += tracks(c);
        // Devices line up at their left sides, and groups at the outside of their frames.
        let of_devices = |f: fn(&Item) -> i32| of.iter().map(|&i| &items[i]).filter(|i| i.stretch).map(f).max().unwrap_or(0);
        let (left, stretched) = (of_devices(|i| i.left), of_devices(|i| i.width));
        let mut end = x;
        for &i in &of {
            let own = &items[i];
            width[i] = if own.stretch { stretched } else { own.width };
            at[i] = (x + if own.stretch { left } else { own.left }, y[i]);
            end = end.max(at[i].0 + width[i] + own.right);
        }
        x = end;
    }
    x += tracks(count);
    let high = (0..items.len()).map(|i| y[i] + items[i].height).max().unwrap_or(0);
    Arranged { at, width, size: (x, high) }
}

fn order_of(column: &[usize], y: &[i32], count: usize) -> Vec<Vec<usize>> {
    let mut order = vec![Vec::new(); count];
    for (i, &c) in column.iter().enumerate() {
        order[c].push(i);
    }
    order.iter_mut().for_each(|of: &mut Vec<usize>| of.sort_by_key(|&i| y[i]));
    order
}

/// The column of each item: right of everything that feeds it. Cables are looked at in their order,
/// and one that would close a circle doesn't count, so cables added later change little.
fn columns(n: usize, links: &[Link]) -> Vec<usize> {
    let mut next: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut kept: Vec<(usize, usize)> = Vec::new();
    for l in links {
        // What leaves on the left or comes in on the right says nothing about who feeds whom, but
        // the list still names one end first.
        let (a, b) = (l.from.item, l.to.item);
        if a == b || next[a].contains(&b) {
            continue;
        }
        let (mut seen, mut todo) = (vec![false; n], vec![b]);
        while let Some(i) = todo.pop() {
            if !std::mem::replace(&mut seen[i], true) {
                todo.extend(&next[i]);
            }
        }
        if !seen[a] {
            next[a].push(b);
            kept.push((a, b));
        }
    }
    let longest = |least: &[usize]| {
        let mut column = least.to_vec();
        for _ in 0..n {
            let mut moved = false;
            for &(a, b) in &kept {
                if column[b] <= column[a] {
                    column[b] = column[a] + 1;
                    moved = true;
                }
            }
            if !moved {
                break;
            }
        }
        column
    };
    let column = longest(&vec![0; n]);
    // What nothing feeds stands right before the first thing it feeds, not at the far left.
    let mut least = vec![0; n];
    let mut fed = vec![false; n];
    kept.iter().for_each(|k| fed[k.1] = true);
    for i in (0..n).filter(|&i| !fed[i]) {
        if let Some(&(_, b)) = kept.iter().find(|k| k.0 == i) {
            least[i] = column[b] - 1;
        }
    }
    longest(&least)
}

/// The top of each item: under the one before it in its column, and no higher than where the first
/// cable from a column before it comes in level.
fn levels(items: &[Item], links: &[Link], column: &[usize], order: &[Vec<usize>], room: Room) -> Vec<i32> {
    let mut y = vec![0; items.len()];
    for of in order {
        let mut free = 0;
        for &i in of {
            let wish = links.iter().filter(|l| l.line).find_map(|l| {
                let (me, other) = if l.to.item == i { (l.to, l.from) } else if l.from.item == i { (l.from, l.to) } else { return None };
                (column[other.item] < column[i]).then(|| y[other.item] + other.y - me.y)
            });
            y[i] = wish.unwrap_or(0).max(free);
            free = y[i] + items[i].height + room.below;
        }
    }
    y
}

/// Cables that would cross if each ran straight from end to end, and how far they run up or down.
fn tangle(links: &[Link], column: &[usize], y: &[i32]) -> (usize, i64) {
    let lines: Vec<[f64; 4]> = links
        .iter()
        .filter(|l| l.line)
        .map(|l| {
            let at = |t: Tip| (column[t.item] as f64 + if t.right { 0.2 } else { -0.2 }, f64::from(y[t.item] + t.y));
            let (a, b) = (at(l.from), at(l.to));
            if a.0 <= b.0 { [a.0, a.1, b.0, b.1] } else { [b.0, b.1, a.0, a.1] }
        })
        .collect();
    let height = |l: &[f64; 4], x: f64| if l[2] > l[0] { l[1] + (l[3] - l[1]) * (x - l[0]) / (l[2] - l[0]) } else { l[1] };
    let mut crossings = 0;
    for (i, a) in lines.iter().enumerate() {
        for b in &lines[..i] {
            let (from, to) = (a[0].max(b[0]), a[2].min(b[2]));
            if from < to && (height(a, from) - height(b, from)) * (height(a, to) - height(b, to)) < 0.0 {
                crossings += 1;
            }
        }
    }
    (crossings, lines.iter().map(|l| (l[3] - l[1]).abs() as i64).sum())
}

/// Items of a column in another order, by the mean height of what they are joined to, where that
/// takes crossings away.
fn untangled(items: &[Item], links: &[Link], column: &[usize], mut order: Vec<Vec<usize>>, listed: Vec<i32>, room: Room) -> Vec<i32> {
    let mut best = (tangle(links, column, &listed), listed.clone());
    let mut y = listed;
    for sweep in 0..12 {
        let rightward = sweep % 2 == 0;
        let count = order.len();
        for k in 0..count {
            let c = if rightward { k } else { count - 1 - k };
            let mean = |i: usize| {
                let (mut sum, mut n) = (0.0, 0.0);
                for l in links {
                    for (me, other) in [(l.to, l.from), (l.from, l.to)] {
                        if me.item == i && if rightward { column[other.item] < c } else { column[other.item] > c } {
                            sum += f64::from(y[other.item] + other.y - me.y);
                            n += 1.0;
                        }
                    }
                }
                if n > 0.0 { sum / n } else { f64::from(y[i]) }
            };
            let mut keyed: Vec<(f64, usize)> = order[c].iter().map(|&i| (mean(i), i)).collect();
            keyed.sort_by(|a, b| a.0.total_cmp(&b.0));
            order[c] = keyed.into_iter().map(|k| k.1).collect();
            y = levels(items, links, column, &order, room);
        }
        let now = tangle(links, column, &y);
        if now < best.0 {
            best = (now, y.clone());
        }
    }
    best.1
}
