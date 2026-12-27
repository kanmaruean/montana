//! The app's icon: the name in white letters on a black tile. Small icons, where seven letters
//! can't be read, have only the M.
//!
//! The letters are outlines of Cinzel (SIL Open Font License), Medium for the name and Bold for
//! the M, so no font is needed to draw them.

type Rgb = [u8; 3];
type Point = [f64; 2];

const TILE: Rgb = [0x0a, 0x0a, 0x0b];
const INK: Rgb = [0xff, 0xff, 0xff];
/// The tile's margin and corner radius, as parts of the icon's width (Apple's 1024-pixel grid).
const MARGIN: f64 = 100.0 / 1024.0;
const RADIUS: f64 = 186.0 / 1024.0;
/// Pixels across from which the name can be read.
const NAME_FROM: usize = 128;

/// Letters in the middle of the tile.
struct Lettering {
    /// The size of the letters, in the units of their path.
    width: f64,
    height: f64,
    /// The part of the tile's width that they take.
    share: f64,
    /// An SVG path of moves, lines and quadratic curves (`M`, `L`, `Q`, `Z`).
    path: &'static str,
}

const NAME: Lettering = Lettering {
    width: 5094.0,
    height: 730.0,
    share: 0.8,
    path: "\
        M747 0L755 81L489 625Q489 625 481 643Q472 660 464 684Q455 708 453 730L443 730L421 659Z\
        M111 641L111 714L0 714L0 704Q1 704 9 704Q16 704 16 704Q43 704 64 688Q85 671 89 641Z\
        M145 657Q145 658 145 659Q145 660 145 662Q145 678 157 692Q168 705 184 705L199 705L199 714\
        L138 714L138 657ZM167 0L176 0L201 73L140 714L80 714ZM176 0L477 594L443 730L155 154ZM756 0\
        L845 714L739 714L686 157L747 0ZM815 641L836 641Q841 671 862 688Q883 704 909 704\
        Q909 704 917 704Q925 704 925 704L925 714L815 714ZM734 657L741 657L741 714L680 714L680 705\
        L695 705Q712 705 723 692Q734 678 734 662Q734 660 734 659Q734 658 734 657ZM1310 100\
        Q1384 100 1447 123Q1509 145 1556 187Q1602 228 1628 286Q1654 343 1654 414Q1654 485 1628 543\
        Q1602 600 1556 642Q1509 683 1447 706Q1384 728 1310 728Q1237 728 1175 706Q1113 683 1066 642\
        Q1019 600 994 543Q968 485 968 414Q968 343 994 286Q1019 228 1066 187Q1113 145 1175 123\
        Q1237 100 1310 100ZM1310 695Q1380 695 1435 660Q1490 624 1522 561Q1553 498 1553 414\
        Q1553 329 1522 267Q1490 204 1435 169Q1380 133 1310 133Q1242 133 1187 169Q1132 204 1100 267\
        Q1068 329 1068 414Q1068 498 1100 561Q1132 624 1187 660Q1242 695 1310 695ZM1793 99L2358 619\
        L2368 728L1804 206ZM1796 652L1796 714L1721 714L1721 704Q1721 704 1730 704\
        Q1738 704 1738 704Q1761 704 1777 689Q1793 674 1793 652ZM1869 652Q1869 674 1886 689\
        Q1902 704 1924 704Q1924 704 1933 704Q1941 704 1941 704L1941 714L1866 714L1866 652ZM1793 99\
        L1868 187L1869 714L1793 714L1793 221Q1793 170 1789 135Q1784 99 1784 99ZM2368 114L2368 603\
        Q2368 636 2370 665Q2372 693 2375 711Q2377 728 2377 728L2368 728L2293 639L2293 114Z\
        M2365 176L2365 114L2440 114L2440 124Q2440 124 2432 124Q2423 124 2423 124Q2401 124 2385 139\
        Q2368 154 2368 176ZM2293 176Q2292 154 2276 139Q2260 124 2237 124Q2237 124 2229 124\
        Q2220 124 2220 124L2220 114L2295 114L2295 176ZM2809 117L2809 714L2717 714L2717 117Z\
        M3043 113L3043 146L2483 146L2483 113ZM3043 144L3043 225L3032 225L3032 212\
        Q3032 183 3015 165Q2998 147 2968 146L2968 144ZM3043 97L3043 123L2933 113Q2952 113 2975 111\
        Q2997 108 3016 104Q3034 100 3043 97ZM2719 650L2719 714L2648 714L2648 704Q2649 704 2655 704\
        Q2660 704 2660 704Q2683 704 2700 688Q2716 672 2717 650ZM2806 650L2809 650\
        Q2809 672 2826 688Q2843 704 2866 704Q2866 704 2872 704Q2877 704 2877 704L2877 714L2806 714\
        ZM2558 144L2558 146Q2528 147 2511 165Q2494 183 2494 212L2494 225L2483 225L2483 144Z\
        M2483 97Q2492 100 2511 104Q2529 108 2552 111Q2574 113 2593 113L2483 123ZM3318 96L3600 708\
        L3491 708L3287 216ZM3127 643Q3116 672 3130 688Q3144 704 3162 704L3170 704L3170 714\
        L2976 714L2976 704Q2976 704 2980 704Q2984 704 2984 704Q3004 704 3026 690Q3048 676 3064 643\
        ZM3318 96L3324 182L3099 711L3032 711L3268 205Q3269 203 3275 190Q3281 176 3289 158\
        Q3296 140 3303 123Q3309 106 3310 96ZM3426 493L3426 526L3164 526L3164 493ZM3465 643\
        L3571 643Q3586 676 3608 690Q3630 704 3650 704Q3650 704 3654 704Q3658 704 3658 704L3658 714\
        L3423 714L3423 704L3431 704Q3448 704 3462 688Q3476 672 3465 643ZM3747 99L4312 619L4322 728\
        L3758 206ZM3750 652L3750 714L3675 714L3675 704Q3675 704 3684 704Q3692 704 3692 704\
        Q3715 704 3731 689Q3747 674 3747 652ZM3823 652Q3823 674 3840 689Q3856 704 3878 704\
        Q3878 704 3887 704Q3895 704 3895 704L3895 714L3820 714L3820 652ZM3747 99L3822 187L3823 714\
        L3747 714L3747 221Q3747 170 3743 135Q3738 99 3738 99ZM4322 114L4322 603Q4322 636 4324 665\
        Q4326 693 4329 711Q4331 728 4331 728L4322 728L4247 639L4247 114ZM4319 176L4319 114\
        L4394 114L4394 124Q4394 124 4386 124Q4377 124 4377 124Q4355 124 4339 139Q4322 154 4322 176\
        ZM4247 176Q4246 154 4230 139Q4214 124 4191 124Q4191 124 4183 124Q4174 124 4174 124\
        L4174 114L4249 114L4249 176ZM4754 96L5036 708L4927 708L4723 216ZM4563 643\
        Q4552 672 4566 688Q4580 704 4598 704L4606 704L4606 714L4412 714L4412 704Q4412 704 4416 704\
        Q4420 704 4420 704Q4440 704 4462 690Q4484 676 4500 643ZM4754 96L4760 182L4535 711L4468 711\
        L4704 205Q4705 203 4711 190Q4717 176 4725 158Q4732 140 4739 123Q4745 106 4746 96ZM4862 493\
        L4862 526L4600 526L4600 493ZM4901 643L5007 643Q5022 676 5044 690Q5066 704 5086 704\
        Q5086 704 5090 704Q5094 704 5094 704L5094 714L4859 714L4859 704L4867 704Q4884 704 4898 688\
        Q4912 672 4901 643Z",
};

const INITIAL: Lettering = Lettering {
    width: 972.0,
    height: 734.0,
    share: 0.7,
    path: "\
        M789 0L797 109L500 624Q500 624 490 642Q480 659 471 684Q461 709 461 734L451 734L412 647Z\
        M111 641L111 714L0 714L0 704Q1 704 9 704Q16 704 16 704Q43 704 64 688Q85 671 89 641Z\
        M155 657Q155 658 155 659Q155 660 155 662Q155 678 167 692Q178 705 194 705L210 705L210 714\
        L148 714L148 657ZM172 0L181 0L216 100L149 714L80 714ZM181 0L508 537L451 734L155 237ZM798 0\
        L893 714L732 714L682 254L789 0ZM862 641L883 641Q888 671 909 688Q930 704 956 704\
        Q956 704 964 704Q972 704 972 704L972 714L862 714ZM726 657L733 657L733 714L672 714L672 705\
        L687 705Q704 705 715 692Q726 678 726 662Q726 660 726 659Q726 658 726 657Z",
};

/// The letters of an icon this many pixels wide.
fn lettering(size: usize) -> &'static Lettering {
    if size < NAME_FROM { &INITIAL } else { &NAME }
}

impl Lettering {
    /// Where the letters stand in an icon of this width: the left and top edge, and the scale.
    fn place(&self, size: f64) -> (f64, f64, f64) {
        let scale = size * (1.0 - 2.0 * MARGIN) * self.share / self.width;
        let middle = |length: f64| (size - length * scale) / 2.0;
        (middle(self.width), middle(self.height), scale)
    }

    /// The outlines, with their curves divided into lines.
    fn outlines(&self) -> Vec<Vec<Point>> {
        const PARTS: usize = 8;
        let contour = |path: &str| {
            let mut points: Vec<Point> = Vec::new();
            for step in path.split(['M', 'L', 'Q']).skip(1) {
                let numbers: Vec<f64> = step.split(' ').filter_map(|n| n.parse().ok()).collect();
                match (points.last().copied(), &numbers[..]) {
                    (Some(from), &[cx, cy, x, y]) => points.extend((1..=PARTS).map(|i| {
                        let t = i as f64 / PARTS as f64;
                        let at = |a: f64, b: f64, c: f64| {
                            (1.0 - t) * (1.0 - t) * a + 2.0 * t * (1.0 - t) * b + t * t * c
                        };
                        [at(from[0], cx, x), at(from[1], cy, y)]
                    })),
                    (_, &[x, y]) => points.push([x, y]),
                    _ => unreachable!("not a step of a path: {step}"),
                }
            }
            points
        };
        self.path.split_terminator('Z').map(contour).collect()
    }

    /// How much of each pixel the letters cover (0 to 1), in an icon of `size` x `size`.
    fn cover(&self, size: usize) -> Vec<f64> {
        /// Lines looked at in each row of pixels. Along a line the cover is exact.
        const LINES: usize = 16;
        let (left, top, scale) = self.place(size as f64);
        let mut edges = Vec::new();
        for outline in self.outlines() {
            let points = outline
                .iter()
                .map(|[x, y]| [left + x * scale, top + y * scale]);
            edges.extend(points.clone().zip(points.cycle().skip(1)));
        }
        let mut cover = vec![0.0; size * size];
        for line in 0..size * LINES {
            let y = (line as f64 + 0.5) / LINES as f64;
            let mut crossings: Vec<(f64, i32)> = edges
                .iter()
                .filter(|([_, y0], [_, y1])| (*y0 <= y) != (*y1 <= y))
                .map(|([x0, y0], [x1, y1])| {
                    let x = x0 + (y - y0) / (y1 - y0) * (x1 - x0);
                    (x, if y0 < y1 { 1 } else { -1 })
                })
                .collect();
            crossings.sort_by(|a, b| a.0.total_cmp(&b.0));
            let row = &mut cover[line / LINES * size..][..size];
            // Letters may lie over each other: inside is where the outlines turn round at all.
            let mut turns = 0;
            for pair in crossings.windows(2) {
                turns += pair[0].1;
                if turns != 0 {
                    let (from, to) = (pair[0].0, pair[1].0);
                    let first = from as usize;
                    for (x, pixel) in (first..).zip(&mut row[first..=to as usize]) {
                        let part = to.min(x as f64 + 1.0) - from.max(x as f64);
                        *pixel += part / LINES as f64;
                    }
                }
            }
        }
        cover
    }
}

/// The icon as `size` x `size` RGBA pixels.
pub fn render(size: usize) -> Vec<u8> {
    let mut pixels = Vec::with_capacity(size * size * 4);
    for (i, ink) in lettering(size).cover(size).into_iter().enumerate() {
        let mix = |a: u8, b: u8| (f64::from(a) + (f64::from(b) - f64::from(a)) * ink).round() as u8;
        pixels.extend([0, 1, 2].map(|c| mix(TILE[c], INK[c])));
        pixels.push(tile_cover(i % size, i / size, size));
    }
    pixels
}

/// The icon as an SVG picture.
pub fn svg() -> String {
    const SIZE: f64 = 1024.0;
    let (left, top, scale) = NAME.place(SIZE);
    let (edge, radius) = (SIZE * MARGIN, SIZE * RADIUS);
    let side = SIZE - 2.0 * edge;
    format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {SIZE} {SIZE}"><rect x="{edge}" y="{edge}" width="{side}" height="{side}" rx="{radius}" fill="{}"/><path transform="translate({left:.2} {top:.2}) scale({scale:.5})" fill="{}" d="{}"/></svg>"#,
        hex(TILE),
        hex(INK),
        NAME.path
    )
}

/// The name alone, in the colour of the text around it.
pub fn name_svg() -> String {
    format!(
        r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {} {}" role="img" aria-label="Montana"><path fill="currentColor" d="{}"/></svg>"#,
        NAME.width, NAME.height, NAME.path
    )
}

/// One picture of a Windows `.ico` file: a bitmap with its rows from the bottom up, then a mask
/// of the pixels to leave out, which the alpha already says.
fn ico_picture(size: usize) -> Vec<u8> {
    let mut picture = Vec::new();
    for n in [40, size as u32, 2 * size as u32] {
        picture.extend(n.to_le_bytes());
    }
    picture.extend([1, 0, 32, 0]); // one plane, 32 bits a pixel
    picture.extend([0; 24]); // not compressed
    for row in render(size).chunks_exact(size * 4).rev() {
        for [r, g, b, a] in row.as_chunks().0 {
            picture.extend([b, g, r, a]);
        }
    }
    picture.resize(picture.len() + size.div_ceil(32) * 4 * size, 0);
    picture
}

/// The app's icon as a Windows `.ico` file.
pub fn ico() -> Vec<u8> {
    let sizes = [16, 24, 32, 48, 64, 128, 256];
    let mut file = vec![0, 0, 1, 0, sizes.len() as u8, 0];
    let mut pictures = Vec::new();
    for size in sizes {
        let picture = ico_picture(size);
        let at = 6 + 16 * sizes.len() + pictures.len();
        // 256 is written as 0.
        file.extend([size as u8, size as u8, 0, 0, 1, 0, 32, 0]);
        file.extend((picture.len() as u32).to_le_bytes());
        file.extend((at as u32).to_le_bytes());
        pictures.extend(picture);
    }
    file.extend(pictures);
    file
}

fn hex([r, g, b]: Rgb) -> String {
    format!("#{r:02x}{g:02x}{b:02x}")
}

/// How much of a pixel the tile covers (0 to 255), from 8 x 8 points in it.
fn tile_cover(x: usize, y: usize, size: usize) -> u8 {
    const POINTS: usize = 8;
    // How far a point is past the straight part of the tile's side, towards its corner.
    let past = |pixel: usize, i: usize| {
        let at = (pixel as f64 + (i as f64 + 0.5) / POINTS as f64) / size as f64;
        ((at - 0.5).abs() - (0.5 - MARGIN - RADIUS)).max(0.0)
    };
    let inside = (0..POINTS * POINTS)
        .filter(|i| past(x, i % POINTS).hypot(past(y, i / POINTS)) <= RADIUS)
        .count();
    (inside * 255 / (POINTS * POINTS)) as u8
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIZES: [usize; 9] = [16, 24, 32, 48, 64, 128, 256, 512, 1024];

    #[test]
    fn the_letters_stand_in_the_middle_of_the_tile() {
        for size in SIZES {
            let cover = lettering(size).cover(size);
            let inked = |i: &usize| cover[*i] > 0.0;
            let (mut columns, mut rows) = ([size, 0], [size, 0]);
            for i in (0..size * size).filter(inked) {
                assert!(cover[i] <= 1.0 + 1e-9, "{} at {size}", cover[i]);
                assert_eq!(tile_cover(i % size, i / size, size), 255, "{i} at {size}");
                columns = [columns[0].min(i % size), columns[1].max(i % size)];
                rows = [rows[0].min(i / size), rows[1].max(i / size)];
            }
            for [first, last] in [columns, rows] {
                assert!(
                    first.abs_diff(size - 1 - last) <= 1,
                    "{first} to {last} at {size}"
                );
            }
            assert_eq!(tile_cover(0, 0, size), 0);
        }
    }

    /// The name is seven times as wide as it is high, the M not even twice.
    #[test]
    fn small_icons_have_only_the_initial() {
        for size in SIZES {
            let cover = lettering(size).cover(size);
            let inked = |x: usize, y: usize| cover[y * size + x] > 0.0;
            let columns = (0..size).filter(|&x| (0..size).any(|y| inked(x, y)));
            let rows = (0..size).filter(|&y| (0..size).any(|x| inked(x, y)));
            let (width, height) = (columns.count(), rows.count());
            assert_eq!(
                width < 2 * height,
                size < 128,
                "{width} x {height} at {size}"
            );
        }
    }

    #[test]
    fn letters_are_filled_and_the_holes_in_them_are_not() {
        let size = 1024;
        let cover = NAME.cover(size);
        // Along the middle of the small capitals, the "o" is ink, hole, ink.
        let (left, top, scale) = NAME.place(size as f64);
        let row = (top + 414.0 * scale) as usize;
        let at = |x: f64| cover[row * size + (left + x * scale) as usize];
        assert_eq!([at(1018.0), at(1310.0), at(1603.0)], [1.0, 0.0, 1.0]);
    }

    #[test]
    fn the_windows_icon_holds_the_same_pictures() {
        let file = ico();
        let number = |at: usize| u32::from_le_bytes(file[at..at + 4].try_into().unwrap()) as usize;
        let sizes = [16, 24, 32, 48, 64, 128, 256];
        assert_eq!(file[..6], [0, 0, 1, 0, sizes.len() as u8, 0]);
        let mut end = 6 + sizes.len() * 16;
        for (i, size) in sizes.into_iter().enumerate() {
            let entry = 6 + i * 16;
            assert_eq!(file[entry], (size % 256) as u8);
            assert_eq!(number(entry + 12), end);
            assert_eq!(number(end + 4), size);
            assert_eq!(number(end + 8), 2 * size);
            // Every pixel of the picture, whose rows run from the bottom up.
            let pixels = render(size);
            for (y, row) in pixels.chunks_exact(size * 4).enumerate() {
                let at = end + 40 + (size - 1 - y) * size * 4;
                for (x, p) in row.as_chunks::<4>().0.iter().enumerate() {
                    assert_eq!(file[at + x * 4..][..4], [p[2], p[1], p[0], p[3]]);
                }
            }
            end += number(entry + 8);
        }
        assert_eq!(end, file.len());
    }

    /// The logos in `docs` are this icon; `cargo run -p algo-app --example icon` writes them again.
    #[test]
    fn the_logos_in_the_docs_are_up_to_date() {
        for (file, svg) in [
            (include_str!("../../../docs/logo.svg"), svg()),
            (include_str!("../../../docs/logo-mono.svg"), name_svg()),
        ] {
            assert_eq!(file.trim_end(), svg);
        }
    }
}
