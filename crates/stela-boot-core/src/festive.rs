//! The holidays on Stambha's pages, from 24 December to 1 January: snow and
//! a star on the logo's pillar, and snow falling over the startup menu's
//! sky, behind its tiles and text. It only draws: a flake keeps the pixels
//! under it and puts them back before it moves, so the page itself never
//! changes, and only those few pixels go to the screen again.
use crate::paint::{Area, Paint};
use alloc::vec::Vec;

/// Whether the holidays are on that day, in every year.
pub fn season(month: u8, day: u8) -> bool {
    matches!((month, day), (12, 24..=31) | (1, 1))
}

/// How many flakes fall at once.
const FLAKES: usize = 170;
/// A flake's place is in 1/16 of a screen pixel.
const PART: i32 = 16;
const SNOW: u32 = 0xf1f6ff;
/// Snow in the moonlight, and in its own shadow.
const LIT: u32 = 0xdfe8ff;
const SHADOW: u32 = 0x7587c9;
/// The lights' colours, warm ones most.
const LIGHTS: [u32; 6] = [0xffd27a, 0xff7a4a, 0xffd27a, 0x6fb0ff, 0xffd27a, 0x74e0a4];
/// Page units from a light's middle to the end of its glow.
const GLOW: usize = 9;

/// A sine of `t`, 1024 to a turn, from -256 to 256.
fn sine(t: i64) -> i64 {
    let t = t.rem_euclid(1024);
    let half = t % 512;
    let height = half * (512 - half) / 256;
    if t < 512 { height } else { -height }
}

struct Flake {
    x: i32,
    y: i32,
    /// Down for each [`Snow::fall`].
    speed: i32,
    /// Its side in screen pixels.
    side: usize,
    alpha: i64,
    /// Where it is in its sway to the left and right, of 1024.
    phase: i64,
}

/// One light on the string.
struct Light {
    /// Its glow's top left, in screen pixels.
    left: usize,
    top: usize,
    colour: u32,
    /// How bright it is, of 256.
    bright: i64,
    /// What the page has under its glow, row by row.
    page: Vec<u32>,
}

/// Snow and lights over one page.
pub struct Snow {
    flakes: Vec<Flake>,
    lights: Vec<Light>,
    /// Pixels a flake covers, by index, with what the page has there.
    under: Vec<(usize, u32)>,
    touched: Vec<usize>,
    keep_out: Vec<Area>,
    seed: u32,
}

/// The string of lights over a page `width` units wide: how far down it
/// hangs at unit `x`, in 1/256 of a unit.
fn string(width: usize, x: usize) -> i64 {
    let swags = (width / 260).max(2);
    let span = (width / swags).max(1);
    let along = ((x % span) * 512 / span) as i64;
    (3 + 21 * sine(along) / 256) * 256
}

impl Snow {
    /// Flakes all over `paint`'s page, and the lights of its string.
    pub fn new(paint: &Paint) -> Self {
        let mut snow = Self {
            flakes: Vec::with_capacity(FLAKES),
            lights: Vec::new(),
            under: Vec::new(),
            touched: Vec::new(),
            keep_out: Vec::new(),
            seed: 0x534e_4f57,
        };
        let (width, height) = paint.resolution();
        if width == 0 || height == 0 {
            return snow;
        }
        let scale = paint.unit() as i32;
        for n in 0..FLAKES {
            // Most are far away: small, faint and slow.
            let size = [2, 3, 3, 2, 4, 4, 3, 5, 6, 8][n % 10];
            let flake = Flake {
                x: (snow.next() as usize % width) as i32 * PART,
                y: (snow.next() as usize % height) as i32 * PART,
                speed: scale * (4 + size * 6 + (snow.next() % 8) as i32),
                side: (size * scale) as usize,
                alpha: match size {
                    8 => 105,
                    6 => 150,
                    5 => 200,
                    size => 90 + i64::from(size) * 28,
                } + i64::from(snow.next() % 45),
                phase: i64::from(snow.next() % 1024),
            };
            snow.flakes.push(flake);
        }
        let (units, _) = paint.size();
        let scale = paint.unit();
        for (n, x) in (GLOW + 6..units.saturating_sub(GLOW + 6))
            .step_by(26)
            .enumerate()
        {
            let y = (string(units, x) / 256) as usize + 4;
            let bright = 150 + i64::from(snow.next() % 107);
            snow.lights.push(Light {
                left: (x - GLOW) * scale,
                top: y.saturating_sub(GLOW) * scale,
                colour: LIGHTS[n % LIGHTS.len()],
                bright,
                page: Vec::new(),
            });
        }
        snow
    }

    fn next(&mut self) -> u32 {
        self.seed ^= self.seed << 13;
        self.seed ^= self.seed >> 17;
        self.seed ^= self.seed << 5;
        self.seed
    }

    /// The page was drawn anew, with neither flakes nor lights on it; no
    /// flake may be drawn over `keep_out`.
    pub fn page_drawn(&mut self, paint: &mut Paint, keep_out: Vec<Area>) {
        self.under.clear();
        self.touched.clear();
        self.keep_out = keep_out;
        let side = 2 * GLOW * paint.unit();
        let (width, height) = paint.resolution();
        for light in &mut self.lights {
            light.page.clear();
            for y in light.top..light.top + side {
                for x in light.left..light.left + side {
                    let on = x < width && y < height;
                    light
                        .page
                        .push(if on { paint.pixels()[y * width + x] } else { 0 });
                }
            }
        }
        for n in 0..self.lights.len() {
            self.shine(paint, n);
        }
    }

    /// Draws light `n` as bright as it is now.
    fn shine(&mut self, paint: &mut Paint, n: usize) {
        let unit = paint.unit() as i64;
        let (width, height) = paint.resolution();
        let light = &self.lights[n];
        let reach = GLOW as i64 * unit;
        let side = 2 * GLOW * paint.unit();
        for (at, &page) in light.page.iter().enumerate() {
            let (dx, dy) = ((at % side) as i64, (at / side) as i64);
            let (x, y) = (light.left + dx as usize, light.top + dy as usize);
            if x >= width || y >= height {
                continue;
            }
            // Twice the distance from the middle, to stay in whole pixels.
            let (dx, dy) = (2 * dx + 1 - 2 * reach, 2 * dy + 1 - 2 * reach);
            let far = (dx * dx + dy * dy).unsigned_abs().isqrt() as i64;
            let glow = (2 * reach - far).max(0) * 100 / (2 * reach);
            let glow = glow * glow / 100 * light.bright * 150 / 25600;
            let mut pixel = crate::screen::mix(page, light.colour, glow, 256);
            // The bulb, white at its heart.
            let bulb = (5 * unit + 1 - far).clamp(0, 2) * 128;
            let lit = crate::screen::mix(0x4a3a4a, light.colour, light.bright, 256);
            pixel = crate::screen::mix(pixel, lit, bulb, 256);
            let heart = (3 * unit - far).clamp(0, 2) * light.bright * 90 / 256;
            pixel = crate::screen::mix(pixel, 0xffffff, heart, 256);
            let place = y * width + x;
            if paint.pixels()[place] != pixel {
                paint.set_pixel(place, pixel);
                self.touched.push(place);
            }
        }
    }

    /// Takes the flakes off `paint`.
    fn lift(&mut self, paint: &mut Paint) {
        self.touched.clear();
        while let Some((at, pixel)) = self.under.pop() {
            paint.set_pixel(at, pixel);
            self.touched.push(at);
        }
    }

    /// Takes the flakes and lights off `paint`, which then shows the page
    /// alone.
    pub fn clear(&mut self, paint: &mut Paint) {
        self.lift(paint);
        let side = 2 * GLOW * paint.unit();
        let (width, height) = paint.resolution();
        for light in &mut self.lights {
            for (at, &page) in light.page.iter().enumerate() {
                let (x, y) = (light.left + at % side, light.top + at / side);
                if x < width && y < height {
                    paint.set_pixel(y * width + x, page);
                }
            }
            light.page.clear();
        }
    }

    /// Moves every flake a step and draws it, and lets a few lights twinkle.
    pub fn fall(&mut self, paint: &mut Paint) {
        self.lift(paint);
        let (width, height) = paint.resolution();
        if width == 0 || height == 0 {
            return;
        }
        for _ in 0..self.lights.len().min(3) {
            let n = self.next() as usize % self.lights.len();
            let bright = 90 + i64::from(self.next() % 167);
            self.lights[n].bright = (self.lights[n].bright + bright) / 2;
            self.shine(paint, n);
        }
        let scale = paint.unit();
        let (wide, high) = (width as i32 * PART, height as i32 * PART);
        for flake in &mut self.flakes {
            flake.phase += 9;
            let sway = (sine(flake.phase) * 7 / 256) as i32;
            flake.x = (flake.x + sway * scale as i32).rem_euclid(wide);
            flake.y += flake.speed;
            if flake.y >= high {
                flake.y -= high;
                flake.x = (flake.x + flake.speed * 977).rem_euclid(wide);
            }
            let (left, top) = ((flake.x / PART) as usize, (flake.y / PART) as usize);
            let side = flake.side as i64;
            for y in top..(top + flake.side).min(height) {
                for x in left..(left + flake.side).min(width) {
                    let covered = self.keep_out.iter().any(|&(kx, ky, kw, kh)| {
                        (kx * scale..(kx + kw) * scale).contains(&x)
                            && (ky * scale..(ky + kh) * scale).contains(&y)
                    });
                    if covered {
                        continue;
                    }
                    // Round and soft towards its edge.
                    let (dx, dy) = (
                        2 * (x - left) as i64 + 1 - side,
                        2 * (y - top) as i64 + 1 - side,
                    );
                    let near = side * side - dx * dx - dy * dy;
                    if near <= 0 {
                        continue;
                    }
                    let alpha = flake.alpha * near.min(side * side * 3 / 5) * 5 / (side * side * 3);
                    let at = y * width + x;
                    let page = paint.pixels()[at];
                    self.under.push((at, page));
                    self.touched.push(at);
                    paint.set_pixel(at, crate::screen::mix(page, SNOW, alpha, 256));
                }
            }
        }
    }

    /// The pixels the last step changed, by index; some twice.
    pub fn touched(&self) -> &[usize] {
        &self.touched
    }
}

/// Snow lying from `top` to `bottom` (1/256 of a screen pixel) in column
/// `x`, lit at its top and in shadow below.
fn lie(paint: &mut Paint, x: usize, (top, bottom): (i64, i64), deep: i64) {
    let (_, height) = paint.resolution();
    let first = (top / 256).max(0);
    for y in first..=(bottom / 256).min(height as i64 - 1) {
        let cover = ((y + 1) * 256 - top)
            .clamp(0, 256)
            .min((bottom - y * 256).clamp(0, 256));
        let colour = crate::screen::mix(LIT, SHADOW, y * 256 + 128 - top, deep.max(256));
        paint.blend(x, y as usize, colour, cover);
    }
}

/// Snow on a tile's upper edge, `tile` a square with corners of `radius`.
pub(crate) fn tile_snow(paint: &mut Paint, (left, top, width, _): Area, radius: usize) {
    let unit = paint.unit() as i64;
    let (left, top, width, radius) = (
        left as i64 * unit,
        top as i64 * unit,
        width as i64 * unit,
        radius as i64 * unit,
    );
    let margin = 11 * unit;
    for along in margin..width - margin {
        let side = along.min(width - 1 - along);
        // How far the rounded corner is under the edge here.
        let across = (radius - side).max(0);
        let under = radius * 256
            - ((radius * radius - across * across) * 65536)
                .unsigned_abs()
                .isqrt() as i64;
        let taper = ((side - margin) * 256 / (24 * unit)).clamp(0, 256);
        let taper = taper * (512 - taper) / 256;
        let at = (left + along) * 1024 / unit;
        let hump = 256 + sine(at / 61) / 5 + sine(at / 23 + 300) / 9;
        let thick = 9 * unit * hump * taper / 256;
        let drip = 3 * unit * (256 + sine(at / 17 + 90) * 3 / 4) * taper / 256;
        let edge = top * 256 + under;
        lie(
            paint,
            (left + along) as usize,
            (edge - thick, edge + drip),
            thick + drip,
        );
    }
}

/// A fir standing at unit `x` with its foot at unit row `foot`, `tall`
/// units high, snow on its branches.
fn fir(paint: &mut Paint, x: usize, foot: usize, tall: usize) {
    let unit = paint.unit() as i64;
    let (width, height) = paint.resolution();
    let (cx, foot, tall) = (x as i64 * unit, foot as i64 * unit, tall as i64 * unit);
    let top = foot - tall;
    let step = (tall / 4).max(1);
    for y in top.max(0)..foot.min(height as i64) {
        let down = y - top;
        // Four tiers, each wider than the one above and starting inside it.
        let tier = (down / step).min(3);
        let within = down - tier * step;
        // Branches end in points along the edge, lower ones hang further out.
        let points = sine(down * 1024 / (5 * unit) + tier * 260) * unit;
        let half = (tier * tall * 5 / 100 + within * tall * 11 / 100 / step) * 256 + points + 160;
        // The snow on the branches: a rim, heavier towards each tier's foot.
        let rim = (150 * unit + 330 * unit * within / step).max(256);
        for px in cx - half / 256 - 1..=cx + half / 256 + 1 {
            if px < 0 || px >= width as i64 {
                continue;
            }
            let off = (px - cx).abs() * 256;
            let cover = (half - off).clamp(0, 256);
            // The moon stands to the left: that side is lighter.
            let side = 128 + (px - cx) * 128 * 256 / half.max(256);
            let needles = crate::screen::mix(0x2f6470, 0x123044, side, 256);
            // Under the tier above it is dark.
            let shade = if tier > 0 {
                (110 - within * 330 / step).max(0)
            } else {
                0
            };
            let needles = crate::screen::mix(needles, 0x0a1a2c, shade, 256);
            paint.blend(px as usize, y as usize, needles, cover);
            let snowy = (off - half + rim).clamp(0, 256).min(cover);
            let light = if px < cx { 240 } else { 185 };
            paint.blend(px as usize, y as usize, LIT, snowy * light / 256);
        }
    }
    // A cap on its tip.
    paint.disc((x as i64, top / unit + 2), 2, LIT);
}

/// The holidays' land and string on a page just given its sky: snow along
/// the foot, rising to both sides of the text, with firs on it, and the
/// string the lights hang from.
pub fn scene(paint: &mut Paint) {
    let (width, height) = paint.resolution();
    let (units, rows) = paint.size();
    let unit = paint.unit() as i64;
    if units == 0 || rows == 0 {
        return;
    }
    let middle = units as i64 / 2;
    // The rows of snow at unit `x`, in 1/256 of a unit: none higher than the
    // keys' line where the text is.
    let land = |x256: i64, back: bool| {
        let out = ((x256 - middle * 256).abs() - 330 * 256).max(0);
        let room = (middle - 330).max(1);
        let rise = (out / room).min(256);
        let rise = rise * rise / 256;
        let (base, high, turn) = if back { (12, 96, 700) } else { (13, 58, 0) };
        let wave = sine(x256 / 190 + turn) * (2 * 256 + rise * 9) / 256
            + sine(x256 / 83 + 3 * turn) * (256 + rise * 3) / 256;
        // On a narrow page the hills stay low.
        base * 256 + high * rise * room.min(320) / 320 + wave
    };
    for x in 0..width {
        let x256 = x as i64 * 256 / unit;
        let top = height as i64 * 256 - land(x256, true) * unit;
        for y in (top / 256).max(0)..height as i64 {
            let cover = ((y + 1) * 256 - top).clamp(0, 256);
            let colour = crate::screen::mix(0x47559f, 0x2a3478, y * 256 - top, 70 * 256 * unit);
            paint.blend(x, y as usize, colour, cover);
        }
    }
    for (from_side, tall) in [(34, 92), (78, 66), (118, 104), (168, 58), (214, 44)] {
        if from_side + 380 > units / 2 {
            break;
        }
        for x in [from_side, units - from_side - 12] {
            let snow = (land(x as i64 * 256, false) / 256).max(0) as usize;
            let foot = (rows + 4).saturating_sub(snow);
            fir(paint, x, foot, tall);
        }
    }
    for x in 0..width {
        let top = height as i64 * 256 - land(x as i64 * 256 / unit, false) * unit;
        lie(paint, x, (top, height as i64 * 256), 46 * 256 * unit);
    }
    for x in 0..units {
        let y = string(units, x) / 256;
        let next = string(units, x + 1) / 256;
        if (y - next).abs() < 8 {
            paint.line((x as i64, y), (x as i64 + 1, next), 1, 0x05071a);
        }
    }
}

/// The holidays on the logo at (`x`, `y`), in tenths of the icon's 1024
/// units: snow on the pillar's dome and ledges, and a star above it.
pub(crate) fn ornament(x: i64, y: i64) -> Option<u32> {
    const WHITE: u32 = 0xf6f9ff;
    const SHADE: u32 = 0xb9c8ec;
    // The star: four long points about (512, 58), and a small round heart.
    let (dx, dy) = ((x - 5120).unsigned_abs(), (y - 580).unsigned_abs());
    let reach = |across: u64, down: u64| (across * 64).isqrt() + (down * 64).isqrt();
    if reach(dx, dy) <= (560u64 * 64).isqrt() || dx * dx + dy * dy <= 175 * 175 {
        return Some(0xfff2c0);
    }
    // A wave up to `height`, once every `length`.
    let wave = |length: i64, height: i64| {
        let at = (x * 2).rem_euclid(length * 2);
        (if at < length { at } else { length * 2 - at }) * height / length
    };
    let bumps = wave(1310, 70) + wave(470, 40);
    let cap = |left: i64, right: i64, ledge: i64, thick: i64| {
        // Thinner towards both ends, where it slid off.
        let end = (x - left).min(right - x);
        if end < 0 {
            return None;
        }
        let thick = thick * end.min(260) / 260;
        let (top, bottom) = (
            ledge - thick - bumps * thick / 260,
            ledge + thick / 3 + bumps / 2,
        );
        (top..bottom)
            .contains(&y)
            .then(|| crate::screen::mix(WHITE, SHADE, y - top, (bottom - top).max(1)))
    };
    // On the dome: a cap that follows its curve.
    let (rx, ry) = (960, 660);
    let (cx, cy) = (x - 5120, y - 1690);
    let on_dome =
        cy < -250 + bumps && (cx * ry) * (cx * ry) + (cy * rx) * (cy * rx) <= (rx * ry) * (rx * ry);
    if on_dome {
        return Some(crate::screen::mix(WHITE, SHADE, y - 1030, 700));
    }
    let shaft = (4096..6144).contains(&x);
    cap(2860, 7380, 1690, 210)
        .or_else(|| (!shaft).then(|| cap(3370, 6870, 7762, 130)).flatten())
        .or_else(|| {
            (!(3430..6809).contains(&x))
                .then(|| cap(2760, 7480, 8192, 130))
                .flatten()
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::psf::Font;

    static SPLEEN: &[u8] = include_bytes!("../../stela-boot/src/console/spleen-8x16.psfu");

    fn page(scale: usize) -> Paint {
        let mut paint = Paint::new(Font::parse(SPLEEN).unwrap(), 640, 400, scale);
        paint.backdrop();
        paint
    }

    #[test]
    fn the_holidays_run_from_christmas_eve_to_new_year() {
        let on: Vec<(u8, u8)> = (1..=12)
            .flat_map(|month| (1..=31).map(move |day| (month, day)))
            .filter(|&(month, day)| season(month, day))
            .collect();
        assert_eq!(on.len(), 9);
        assert!(on.contains(&(12, 24)) && on.contains(&(12, 31)) && on.contains(&(1, 1)));
        // What a clock that lost its battery or a bad firmware may say.
        assert!(!season(0, 0) && !season(255, 255) && !season(1, 2));
    }

    #[test]
    fn the_snow_leaves_the_page_as_it_was() {
        for scale in [1, 2, 3] {
            let mut paint = page(scale);
            let plain = paint.pixels().to_vec();
            let mut snow = Snow::new(&paint);
            snow.page_drawn(&mut paint, Vec::new());
            for _ in 0..500 {
                snow.fall(&mut paint);
            }
            assert_ne!(paint.pixels(), &plain[..]);
            snow.clear(&mut paint);
            assert_eq!(paint.pixels(), &plain[..]);
        }
    }

    #[test]
    fn a_step_names_every_pixel_it_changed_and_never_many() {
        let mut paint = page(2);
        let mut snow = Snow::new(&paint);
        snow.page_drawn(&mut paint, Vec::new());
        let mut shown = paint.pixels().to_vec();
        for _ in 0..300 {
            snow.fall(&mut paint);
            // Under a fiftieth of a 1080p page, at the same scale.
            assert!(snow.touched().len() < 40_000, "{}", snow.touched().len());
            for &at in snow.touched() {
                shown[at] = paint.pixels()[at];
            }
            assert_eq!(shown, paint.pixels());
        }
    }

    #[test]
    fn no_flake_falls_over_the_tiles_and_text() {
        let mut paint = page(2);
        let plain = paint.pixels().to_vec();
        let mut snow = Snow::new(&paint);
        snow.page_drawn(&mut paint, Vec::from([(40, 50, 200, 100)]));
        for _ in 0..600 {
            snow.fall(&mut paint);
            for y in 100..300 {
                assert_eq!(
                    paint.pixels()[y * 640 + 80..y * 640 + 480],
                    plain[y * 640 + 80..y * 640 + 480]
                );
            }
        }
    }

    #[test]
    fn every_size_of_page_takes_the_scene() {
        for (width, height) in [
            (1, 1),
            (3, 900),
            (900, 3),
            (100, 100),
            (640, 480),
            (1001, 777),
        ] {
            for scale in [1, 2, 4] {
                let mut paint = Paint::new(Font::parse(SPLEEN).unwrap(), width, height, scale);
                scene(&mut paint);
                tile_snow(&mut paint, (width / 2, height / 2, 150, 150), 34);
                let mut snow = Snow::new(&paint);
                snow.page_drawn(&mut paint, Vec::new());
                (0..50).for_each(|_| snow.fall(&mut paint));
                snow.clear(&mut paint);
            }
        }
    }

    #[test]
    fn a_page_without_pixels_takes_no_snow() {
        let mut paint = Paint::new(Font::parse(SPLEEN).unwrap(), 0, 0, 1);
        let mut snow = Snow::new(&paint);
        snow.page_drawn(&mut paint, Vec::new());
        scene(&mut paint);
        snow.fall(&mut paint);
        snow.clear(&mut paint);
        assert!(snow.touched().is_empty());
    }
}
