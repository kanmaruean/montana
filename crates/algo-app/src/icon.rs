//! The app's icon: the name in white letters on a black tile. Small icons, where seven letters
//! can't be read, have only the M.
//!
//! The letters are outlines of EB Garamond (SIL Open Font License), Medium for the name and
//! SemiBold for the M, so no font is needed to draw them.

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
    width: 3604.0,
    height: 671.0,
    share: 0.8,
    path: "\
        M28 661Q15 661 8 659Q0 656 0 649Q0 642 9 639Q17 635 32 631Q56 625 73 606Q89 587 94 553\
        Q104 478 112 402Q120 325 126 256Q132 186 134 132Q134 125 134 116Q134 107 133 99\
        Q133 88 130 79Q126 69 115 62Q99 49 83 44Q67 38 47 34Q36 32 30 27Q23 21 23 14Q23 5 32 3\
        Q41 1 55 1Q67 1 88 2Q109 3 134 5Q159 6 182 7Q204 8 219 8Q226 8 232 13Q238 17 240 25\
        Q245 43 251 62Q256 81 263 101L417 484Q420 490 427 491Q433 492 436 486L614 103\
        Q620 80 625 59Q629 37 633 22Q636 9 645 9L683 9Q717 9 755 5Q793 0 813 0Q820 0 828 3\
        Q836 5 836 12Q836 20 830 24Q824 28 811 33Q800 37 787 42Q774 47 763 52Q747 59 738 71\
        Q729 82 730 101Q730 172 733 231Q736 289 739 342Q741 395 745 448Q749 501 752 561\
        Q754 590 773 607Q792 623 827 630Q841 633 849 637Q856 641 856 649Q856 655 849 658\
        Q842 661 830 661Q805 661 784 660Q763 658 743 657Q722 656 700 656Q680 656 663 657\
        Q646 658 627 660Q608 661 582 661Q571 661 564 659Q556 656 556 649Q556 642 564 637\
        Q571 632 585 630Q617 625 629 610Q641 594 641 561Q640 492 639 433Q637 374 634 317\
        Q631 259 628 195Q628 186 624 187Q619 187 614 196L398 660Q395 668 387 668Q379 667 377 660\
        Q334 543 287 430Q239 316 187 192Q184 186 179 187Q173 188 172 195Q165 258 160 317\
        Q154 376 152 434Q149 492 149 554Q149 582 167 603Q184 623 217 630Q232 633 241 637\
        Q249 641 249 649Q249 655 241 658Q233 661 221 661Q194 661 180 660Q166 658 155 658\
        Q144 657 124 657Q105 657 91 658Q76 659 62 660Q47 661 28 661ZM1103 671Q1046 671 1000 645\
        Q953 618 926 572Q899 526 899 467Q899 423 916 382Q933 341 964 308Q995 275 1036 256\
        Q1077 236 1124 236Q1183 236 1231 265Q1279 293 1307 339Q1335 385 1335 440Q1335 500 1309 553\
        Q1283 606 1232 639Q1180 671 1103 671ZM1124 636Q1153 636 1176 625Q1199 613 1212 589\
        Q1224 566 1229 533Q1233 499 1233 464Q1233 414 1217 370Q1201 326 1173 299Q1145 272 1107 272\
        Q1084 272 1066 280Q1047 287 1032 305Q1013 328 1007 365Q1001 401 1001 444Q1001 492 1017 536\
        Q1033 580 1061 608Q1088 636 1124 636ZM1409 660Q1401 660 1395 657Q1389 654 1389 648\
        Q1389 640 1396 637Q1402 633 1412 630Q1427 626 1440 619Q1453 612 1453 592L1453 372\
        Q1453 347 1448 330Q1442 312 1418 306Q1414 305 1411 302Q1408 298 1408 292Q1408 279 1417 278\
        Q1452 269 1481 256Q1509 243 1533 227Q1536 225 1540 223Q1543 221 1546 221Q1550 221 1552 224\
        Q1553 226 1553 230Q1553 237 1551 257Q1548 277 1548 291Q1548 295 1549 299Q1549 303 1550 304\
        Q1585 271 1623 254Q1660 237 1707 237Q1757 237 1790 276Q1823 315 1823 377L1823 593\
        Q1823 613 1837 619Q1850 625 1865 630Q1873 633 1880 637Q1887 641 1887 649Q1887 656 1881 658\
        Q1874 660 1868 660Q1848 660 1835 659Q1821 657 1809 656Q1796 655 1778 655Q1761 655 1748 656\
        Q1735 657 1722 659Q1708 660 1688 660Q1683 660 1676 658Q1669 656 1669 649Q1669 641 1676 637\
        Q1683 633 1691 630Q1706 625 1719 619Q1732 613 1732 593L1732 386Q1732 344 1710 321\
        Q1687 298 1651 297Q1620 297 1597 307Q1573 316 1553 332Q1549 336 1547 342Q1545 348 1545 353\
        L1545 593Q1545 613 1558 620Q1571 626 1585 630Q1607 637 1607 648Q1607 654 1602 657\
        Q1597 660 1588 660Q1568 660 1555 659Q1541 657 1530 656Q1518 655 1500 655Q1483 655 1470 656\
        Q1457 657 1443 659Q1429 660 1409 660ZM2101 671Q2046 671 2017 640Q1987 609 1987 549\
        L1987 317Q1987 309 1981 306Q1974 302 1955 302L1947 302Q1941 302 1937 294Q1933 285 1933 277\
        Q1933 275 1936 272Q1938 268 1940 267Q1961 254 1982 239Q2002 223 2020 207Q2037 191 2049 179\
        Q2055 174 2059 170Q2063 166 2069 166Q2075 166 2080 169Q2084 172 2083 181L2077 230\
        Q2076 242 2083 246Q2089 250 2101 250L2217 250Q2220 250 2223 257Q2226 264 2226 271\
        Q2226 282 2223 292Q2220 302 2216 302L2119 302Q2094 302 2087 307Q2079 312 2079 330L2079 524\
        Q2079 566 2096 589Q2113 611 2144 611Q2173 611 2188 606Q2203 601 2215 594Q2218 592 2220 592\
        Q2225 592 2227 597Q2228 602 2228 608Q2228 614 2210 629Q2192 644 2163 658Q2134 671 2101 671\
        ZM2357 671Q2336 671 2316 658Q2296 644 2283 624Q2270 603 2270 583Q2270 550 2289 530\
        Q2307 510 2346 494L2443 453Q2463 445 2467 439Q2471 432 2472 412L2474 351Q2475 324 2461 306\
        Q2447 288 2420 288Q2406 288 2392 294Q2377 299 2368 306Q2363 310 2362 317Q2360 324 2360 332\
        Q2360 337 2361 344Q2361 350 2361 354Q2361 360 2348 369Q2334 377 2317 384Q2299 391 2287 391\
        Q2281 391 2278 388Q2274 384 2274 378Q2274 362 2285 345Q2295 327 2316 309Q2340 288 2369 272\
        Q2397 255 2425 246Q2452 237 2473 237Q2515 237 2542 266Q2568 294 2566 339L2561 565\
        Q2560 587 2570 601Q2580 615 2595 615Q2618 615 2631 603Q2635 599 2638 599Q2643 599 2647 602\
        Q2650 605 2650 610Q2650 622 2636 635Q2619 652 2600 662Q2580 671 2562 671Q2512 671 2482 617\
        L2479 617Q2446 645 2417 658Q2388 671 2357 671ZM2409 617Q2426 617 2438 612\
        Q2449 606 2458 596Q2463 591 2466 584Q2468 576 2469 560L2471 503Q2472 493 2470 489\
        Q2468 484 2462 484Q2460 484 2456 485Q2452 486 2445 489Q2400 506 2382 525Q2364 543 2364 565\
        Q2364 592 2379 605Q2393 617 2409 617ZM2692 660Q2684 660 2678 657Q2672 654 2672 648\
        Q2672 640 2679 637Q2685 633 2695 630Q2710 626 2723 619Q2736 612 2736 592L2736 372\
        Q2736 347 2731 330Q2725 312 2701 306Q2697 305 2694 302Q2691 298 2691 292Q2691 279 2700 278\
        Q2735 269 2764 256Q2792 243 2816 227Q2819 225 2823 223Q2826 221 2829 221Q2833 221 2835 224\
        Q2836 226 2836 230Q2836 237 2834 257Q2831 277 2831 291Q2831 295 2832 299Q2832 303 2833 304\
        Q2868 271 2906 254Q2943 237 2990 237Q3040 237 3073 276Q3106 315 3106 377L3106 593\
        Q3106 613 3120 619Q3133 625 3148 630Q3156 633 3163 637Q3170 641 3170 649Q3170 656 3164 658\
        Q3157 660 3151 660Q3131 660 3118 659Q3104 657 3092 656Q3079 655 3061 655Q3044 655 3031 656\
        Q3018 657 3005 659Q2991 660 2971 660Q2966 660 2959 658Q2952 656 2952 649Q2952 641 2959 637\
        Q2966 633 2974 630Q2989 625 3002 619Q3015 613 3015 593L3015 386Q3015 344 2993 321\
        Q2970 298 2934 297Q2903 297 2880 307Q2856 316 2836 332Q2832 336 2830 342Q2828 348 2828 353\
        L2828 593Q2828 613 2841 620Q2854 626 2868 630Q2890 637 2890 648Q2890 654 2885 657\
        Q2880 660 2871 660Q2851 660 2838 659Q2824 657 2813 656Q2801 655 2783 655Q2766 655 2753 656\
        Q2740 657 2726 659Q2712 660 2692 660ZM3311 671Q3290 671 3270 658Q3250 644 3237 624\
        Q3224 603 3224 583Q3224 550 3243 530Q3261 510 3300 494L3397 453Q3417 445 3421 439\
        Q3425 432 3426 412L3428 351Q3429 324 3415 306Q3401 288 3374 288Q3360 288 3346 294\
        Q3331 299 3322 306Q3317 310 3316 317Q3314 324 3314 332Q3314 337 3315 344Q3315 350 3315 354\
        Q3315 360 3302 369Q3288 377 3271 384Q3253 391 3241 391Q3235 391 3232 388Q3228 384 3228 378\
        Q3228 362 3239 345Q3249 327 3270 309Q3294 288 3323 272Q3351 255 3379 246Q3406 237 3427 237\
        Q3469 237 3496 266Q3522 294 3520 339L3515 565Q3514 587 3524 601Q3534 615 3549 615\
        Q3572 615 3585 603Q3589 599 3592 599Q3597 599 3601 602Q3604 605 3604 610Q3604 622 3590 635\
        Q3573 652 3554 662Q3534 671 3516 671Q3466 671 3436 617L3433 617Q3400 645 3371 658\
        Q3342 671 3311 671ZM3363 617Q3380 617 3392 612Q3403 606 3412 596Q3417 591 3420 584\
        Q3422 576 3423 560L3425 503Q3426 493 3424 489Q3422 484 3416 484Q3414 484 3410 485\
        Q3406 486 3399 489Q3354 506 3336 525Q3318 543 3318 565Q3318 592 3333 605Q3347 617 3363 617\
        Z",
};

const INITIAL: Lettering = Lettering {
    width: 865.0,
    height: 669.0,
    share: 0.7,
    path: "\
        M25 661Q13 661 7 658Q0 654 0 648Q0 640 9 637Q17 633 29 630Q53 623 70 603Q87 583 91 551\
        Q99 490 107 418Q114 346 121 273Q127 200 131 136Q131 129 131 120Q131 111 131 102\
        Q130 87 126 78Q121 68 110 60Q96 50 81 45Q66 39 47 35Q36 33 30 28Q23 22 23 14Q23 6 31 3\
        Q39 0 52 0Q65 0 87 1Q109 2 135 4Q160 5 185 6Q210 7 229 7Q237 7 243 12Q249 17 251 24\
        Q257 43 263 61Q269 79 276 99L426 466Q429 471 434 472Q439 472 441 467L602 109Q609 80 614 58\
        Q618 36 622 23Q625 10 635 10L676 10Q714 8 756 4Q798 0 821 0Q829 0 837 3Q844 5 844 13\
        Q844 21 838 25Q832 29 820 34Q812 36 801 41Q790 45 782 49Q761 58 751 72Q740 86 741 112\
        Q742 183 745 240Q748 296 751 346Q753 395 757 447Q761 498 764 560Q766 588 786 604\
        Q805 620 838 628Q850 631 858 635Q865 639 865 647Q865 654 859 657Q852 660 841 660\
        Q818 660 793 659Q768 658 745 657Q721 656 700 656Q680 656 659 657Q638 658 616 660\
        Q594 661 570 661Q560 661 553 658Q545 654 545 648Q545 640 553 635Q560 630 572 628\
        Q606 621 620 607Q633 593 631 560Q630 495 628 435Q626 375 624 316Q622 257 619 197\
        Q618 189 615 190Q611 190 607 198L403 658Q399 669 390 668Q381 666 378 658Q332 542 282 429\
        Q231 315 182 198Q179 190 174 192Q168 194 167 203Q162 259 158 319Q154 378 153 437\
        Q152 496 152 554Q152 581 170 600Q187 619 223 628Q235 630 244 635Q252 639 252 647\
        Q252 654 244 657Q236 660 226 660Q199 660 185 659Q171 658 159 657Q147 656 127 656\
        Q106 656 88 657Q69 658 53 660Q37 661 25 661Z",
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

    /// The name is five times as wide as it is high, the M not even twice.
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
        // Along the middle of the small letters, the "o" is ink, hole, ink.
        let (left, top, scale) = NAME.place(size as f64);
        let row = (top + 450.0 * scale) as usize;
        let at = |x: f64| cover[row * size + (left + x * scale) as usize];
        assert_eq!([at(950.0), at(1117.0), at(1284.0)], [1.0, 0.0, 1.0]);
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
