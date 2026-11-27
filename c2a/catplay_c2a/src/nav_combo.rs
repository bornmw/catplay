//! HUD combo formatting (shared by the live bridge and the self-test).
//!
//! The A6 renders `after_maneuver_road_name` VERBATIM (any literal
//! string; the de/km locale does not normalize it — confirmed in-car).
//!
//! Format (v4): `"<label> <dist>"` — the street/exit label renders as
//! usual, the distance appended as a RIGHT-ALIGNED suffix
//! (space-padded to the 20-char field): "Lincoln Pl     200ft". When
//! the label does not fit, it is cut from the right and the distance
//! follows with ONE space: "A Very Long Pla 50ft".
//!
//! The displayed distance is the band's LOWER BOUND — "1mi" in the
//! [1mi, 1.1mi) bracket, "200ft" in [200ft, 300ft) — stable between
//! repaints. Band 0 ([0, 5ft)) has no suffix: the plain street name.

pub const HUD_MAX: usize = 20;

/// Display step bands — strictly ordered LOWER bounds in meters.
/// Band 0 = [0, LOWER_BOUNDS[0]) — no distance suffix (plain street
/// name). Band i (1..=52) = [LOWER_BOUNDS[i-1], LOWER_BOUNDS[i]) and
/// displays LOWER_BOUNDS[i-1]; the last band [200mi, inf) displays
/// ">200mi".
const LOWER_BOUNDS: [f64; 52] = [
    1.524, 7.62, 15.24, 30.48, 60.96, 91.44, 121.92, 152.4,
    321.8688, 482.8032, 643.7376, 804.672, 965.6064, 1126.5408, 1287.4752,
    1448.4096, 1609.344, 1770.2784, 1931.2128, 2092.1472, 2253.0816,
    2414.016, 2574.9504, 2735.8848, 2896.8192, 3057.7536, 3218.688,
    4828.032, 6437.376, 8046.72, 9656.064, 11265.408, 12874.752, 14484.096,
    16093.44, 17702.784, 19312.128, 20921.472, 22530.816, 24140.16,
    25749.504, 27358.848, 28968.192, 30577.536, 32186.88, 48280.32,
    64373.76, 80467.2, 120700.8, 160934.4, 241401.6, 321868.8,
];

/// The HUD token for each band (band 1..=52, index = band - 1): the
/// band's LOWER bound.
const BAND_TOKENS: [&str; 52] = [
    "5ft", "25ft", "50ft", "100ft", "200ft", "300ft", "400ft", "500ft",
    "0.2mi", "0.3mi", "0.4mi", "0.5mi", "0.6mi", "0.7mi", "0.8mi", "0.9mi",
    "1mi", "1.1mi", "1.2mi", "1.3mi", "1.4mi", "1.5mi", "1.6mi", "1.7mi",
    "1.8mi", "1.9mi", "2mi", "3mi", "4mi", "5mi", "6mi", "7mi", "8mi", "9mi",
    "10mi", "11mi", "12mi", "13mi", "14mi", "15mi", "16mi", "17mi", "18mi",
    "19mi", ">20mi", ">30mi", ">40mi", ">50mi", ">75mi", ">100mi", ">150mi",
    ">200mi",
];

/// Step band id for a distance: 0 = [0, 5ft) (no suffix), band i
/// (1..=52) = [LOWER_BOUNDS[i-1], LOWER_BOUNDS[i]). The bridge repaints
/// (fresh TX index) only when the distance crosses into a new band.
pub fn distance_step(meters: u32) -> u32 {
    LOWER_BOUNDS
        .partition_point(|&b| b <= meters as f64) as u32
}

/// The distance token for the HUD: the band's LOWER BOUND (e.g. "1mi"
/// in the [1mi, 1.1mi) bracket). Band 0 ([0, 5ft)) has no token — the
/// caller keeps the plain road name. Shares the exact band lookup with
/// `distance_step`, so the two can never disagree at a threshold.
pub fn format_distance(meters: u32) -> Option<String> {
    let band = distance_step(meters);
    (1..=BAND_TOKENS.len() as u32)
        .contains(&band)
        .then(|| BAND_TOKENS[band as usize - 1].to_string())
}

/// Conservative exit-label normalization: the iPhone sends pre-formatted
/// labels ("Exit 12A" / "Ausfahrt 12"); reduce to "Ext <id>" (one char
/// shorter, leaves room for the street name). Unrecognizable labels are
/// preserved as-is.
pub fn format_exit_label(exit: &str) -> String {
    let t = exit.trim();
    // Trailing identifier: digits with an optional letter suffix.
    let ident = t
        .rsplit(' ')
        .next()
        .filter(|tok| !tok.is_empty() && is_exit_ident(tok))
        .map(|tok| tok.to_string());
    match ident {
        Some(id) => format!("Ext {id}"),
        None => t.to_string(),
    }
}

fn is_exit_ident(tok: &str) -> bool {
    let mut chars = tok.chars();
    match chars.next() {
        Some(c) if c.is_ascii_digit() => chars.all(|c| c.is_ascii_uppercase() || c.is_ascii_digit()),
        _ => false,
    }
}

/// HUD combo: `"<label> <dist>"` — label first, distance as a
/// right-aligned suffix, the full string exactly HUD_MAX chars:
/// "Lincoln Pl     200ft". Over the cap: the label is cut from the
/// right (a trailing space left by the cut is trimmed, which may
/// lengthen the gap to keep the 20-char invariant) and the distance
/// follows with one space: "A Very Long Pla 50ft".
///
/// Returns None when the distance is in band 0 ([0, 5ft) — includes
/// meters == 0, the route start): no suffix, the caller keeps the
/// plain road name. No label: the right-aligned distance token alone.
pub fn format_combo(meters: u32, exit: Option<&str>, street: Option<&str>) -> Option<String> {
    let Some(dist) = format_distance(meters) else {
        return None;
    };
    let dist_len = dist.chars().count();
    let label = exit
        .map(format_exit_label)
        .filter(|l| !l.is_empty())
        .or_else(|| street.map(|s| s.trim().to_string()))
        .filter(|l| !l.is_empty())
        .map(|l| l.chars().take(HUD_MAX - dist_len - 1).collect::<String>())
        .map(|l| l.trim_end().to_string())
        .unwrap_or_default();
    if label.is_empty() {
        // No label: the distance token alone, RIGHT-aligned in the
        // 20-char field (">" — Rust pads strings left by default).
        return Some(format!("{:>width$}", dist, width = HUD_MAX));
    }
    // label fits (<= HUD_MAX - dist_len - 1) => pad >= 1 always.
    let pad = HUD_MAX - label.chars().count() - dist_len;
    Some(format!("{label}{}{}", " ".repeat(pad), dist))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_formatting_band_tokens() {
        // Wire distances are integer meters; the token switches at the
        // first integer meter at/above each lower bound.
        // Band 0: [0, 5ft) — no token (plain street name).
        assert_eq!(format_distance(0), None);
        assert_eq!(format_distance(1), None);
        assert_eq!(format_distance(2), Some("5ft".into()));
        assert_eq!(format_distance(7), Some("5ft".into()));
        assert_eq!(format_distance(8), Some("25ft".into()));
        assert_eq!(format_distance(15), Some("25ft".into()));
        assert_eq!(format_distance(16), Some("50ft".into()));
        assert_eq!(format_distance(30), Some("50ft".into()));
        assert_eq!(format_distance(31), Some("100ft".into()));
        assert_eq!(format_distance(60), Some("100ft".into()));
        assert_eq!(format_distance(61), Some("200ft".into()));
        assert_eq!(format_distance(91), Some("200ft".into()));
        assert_eq!(format_distance(92), Some("300ft".into()));
        assert_eq!(format_distance(121), Some("300ft".into()));
        assert_eq!(format_distance(122), Some("400ft".into()));
        assert_eq!(format_distance(152), Some("400ft".into()));
        assert_eq!(format_distance(153), Some("500ft".into()));
        assert_eq!(format_distance(321), Some("500ft".into()));
        assert_eq!(format_distance(322), Some("0.2mi".into()));
        assert_eq!(format_distance(804), Some("0.4mi".into()));
        assert_eq!(format_distance(805), Some("0.5mi".into()));
        assert_eq!(format_distance(1448), Some("0.8mi".into()));
        assert_eq!(format_distance(1449), Some("0.9mi".into()));
        assert_eq!(format_distance(1609), Some("0.9mi".into()));
        assert_eq!(format_distance(1610), Some("1mi".into()));
        assert_eq!(format_distance(1770), Some("1mi".into()));
        assert_eq!(format_distance(1771), Some("1.1mi".into()));
        assert_eq!(format_distance(3057), Some("1.8mi".into()));
        assert_eq!(format_distance(3058), Some("1.9mi".into()));
        assert_eq!(format_distance(3218), Some("1.9mi".into()));
        assert_eq!(format_distance(3219), Some("2mi".into()));
        assert_eq!(format_distance(30577), Some("18mi".into()));
        assert_eq!(format_distance(30578), Some("19mi".into()));
        assert_eq!(format_distance(32186), Some("19mi".into()));
        assert_eq!(format_distance(32187), Some(">20mi".into()));
        assert_eq!(format_distance(48280), Some(">20mi".into()));
        assert_eq!(format_distance(48281), Some(">30mi".into()));
        assert_eq!(format_distance(321868), Some(">150mi".into()));
        assert_eq!(format_distance(321869), Some(">200mi".into()));
        assert_eq!(format_distance(u32::MAX), Some(">200mi".into()));
    }

    #[test]
    fn step_boundaries() {
        // Integer meters on both sides of the thresholds.
        assert_eq!(distance_step(0), 0); // band 0 (no suffix)
        assert_eq!(distance_step(1), 0);
        assert_eq!(distance_step(2), 1); // 5ft band
        assert_eq!(distance_step(7), 1);
        assert_eq!(distance_step(8), 2); // 25ft band
        assert_eq!(distance_step(152), 7); // 400ft band
        assert_eq!(distance_step(153), 8); // 500ft band
        assert_eq!(distance_step(321), 8);
        assert_eq!(distance_step(322), 9); // 0.2mi band
        assert_eq!(distance_step(1448), 15); // 0.8mi band
        assert_eq!(distance_step(1449), 16); // 0.9mi band
        assert_eq!(distance_step(3057), 25); // 1.8mi band
        assert_eq!(distance_step(3058), 26); // 1.9mi band
        assert_eq!(distance_step(30577), 43); // 18mi band
        assert_eq!(distance_step(30578), 44); // 19mi band
        assert_eq!(distance_step(321868), 51); // >150mi band
        assert_eq!(distance_step(321869), 52); // >200mi
        assert_eq!(distance_step(u32::MAX), 52);
        // Token and step always agree (shared lookup).
        for m in [0u32, 1, 2, 7, 8, 152, 153, 321, 322, 1448, 1449, 1609, 1610,
                  1770, 1771, 3057, 3058, 3218, 3219, 30577, 30578, 32186,
                  32187, 48280, 48281, 321868, 321869] {
            let tok = format_distance(m);
            let band = distance_step(m);
            if band == 0 {
                assert_eq!(tok, None);
            } else {
                assert_eq!(tok.as_deref(), Some(BAND_TOKENS[band as usize - 1]));
            }
        }
    }

    #[test]
    fn combo_right_aligned_suffix() {
        // "Lincoln Pl" (10) + 6 spaces + "25ft" (4) = 20 (10 m is in
        // the [25ft, 50ft) band => lower bound "25ft").
        assert_eq!(
            format_combo(10, None, Some("Lincoln Pl")),
            Some("Lincoln Pl      25ft".into())
        );
        // Exit label first, same suffix logic: "Ext 30" (6) + 10 spaces + "25ft".
        assert_eq!(
            format_combo(10, Some("Exit 30"), None),
            Some("Ext 30          25ft".into())
        );
        // Longest token: ">200mi" (6). "Some Street" (11) + 3 spaces + ">200mi".
        assert_eq!(
            format_combo(321869, None, Some("Some Street")),
            Some("Some Street   >200mi".into())
        );
        // Lower-bound display: [1mi, 1.1mi) shows "1mi".
        assert_eq!(
            format_combo(1700, None, Some("Main St")),
            Some("Main St          1mi".into())
        );
        // Exit wins over the street name when both are present.
        // "Ext 12A" (7) + 9 spaces + "25ft" (4) = 20.
        assert_eq!(
            format_combo(10, Some("Exit 12A"), Some("I-80 West")),
            Some("Ext 12A         25ft".into())
        );
    }

    #[test]
    fn combo_truncates_label_one_space() {
        // 5ft (3): keep 16 of "A Very Long Place" => "A Very Long Plac".
        assert_eq!(
            format_combo(2, None, Some("A Very Long Place")),
            Some("A Very Long Plac 5ft".into())
        );
    }

    #[test]
    fn combo_truncation_on_space_trims_and_repads() {
        // Cut lands on a space: "A B C D E F G H " (16) -> trim -> 15,
        // gap grows to 2 spaces to keep the 20-char invariant.
        assert_eq!(
            format_combo(2, None, Some("A B C D E F G H  rest")),
            Some("A B C D E F G H  5ft".into())
        );
    }

    #[test]
    fn combo_zero_distance_and_no_label() {
        // Band 0 ([0, 5ft), incl. route start): no suffix — plain name.
        assert_eq!(format_combo(1, Some("Exit 30"), Some("7th Ave")), None);
        assert_eq!(format_combo(0, Some("Exit 30"), Some("7th Ave")), None);
        // No label at all: right-aligned token alone (15 spaces + "500ft").
        assert_eq!(
            format_combo(153, None, None),
            Some(format!("{:>width$}", "500ft", width = HUD_MAX))
        );
        assert_eq!(
            format_combo(153, None, Some("   ")),
            Some(format!("{:>width$}", "500ft", width = HUD_MAX))
        );
        // Exact content (not just length): right alignment.
        // 3219 m is in [2mi, 3mi) => "2mi".
        assert_eq!(
            format_combo(3219, None, None).unwrap(),
            format!("{:>20}", "2mi")
        );
        // Empty/whitespace exit label falls through to the street name.
        // "Main St" (7) + 9 spaces + "25ft" (4) = 20.
        assert_eq!(
            format_combo(10, Some("  "), Some("Main St")),
            Some("Main St         25ft".into())
        );
    }

    #[test]
    fn exit_label_normalization() {
        assert_eq!(format_exit_label("Exit 30"), "Ext 30");
        assert_eq!(format_exit_label("Ext 12A"), "Ext 12A");
        assert_eq!(format_exit_label("Ausfahrt 12"), "Ext 12");
        assert_eq!(format_exit_label("30"), "Ext 30");
        assert_eq!(format_exit_label("Mystery Label"), "Mystery Label");
    }
}
