//! HUD combo formatting (shared by the live bridge and the self-test).
//!
//! The A6 renders `after_maneuver_road_name` VERBATIM (any literal
//! string; the de/km locale does not normalize it — confirmed in-car).
//!
//! Format (v3): `"<label> <dist>"` — the street/exit label renders as
//! usual, the distance is appended as a RIGHT-ALIGNED suffix
//! (space-padded to the 20-char field): "Lincoln Pl     200ft". When
//! the label does not fit, it is cut from the right and the distance
//! follows with ONE space: "A Very Long Pla 50ft".
//!
//! The displayed distance is the STEP BAND VALUE, not the actual
//! distance: "0.3mi" while in the 0.3mi band, "200ft" in the 200ft
//! band — stable between repaints.

pub const HUD_MAX: usize = 20;

/// Display step bands — strictly ordered upper bounds in meters. Band i
/// covers [bounds[i-1], bounds[i]); band 0 covers [0, bounds[0]).
/// 43 bands: 25ft … 500ft, 0.2mi … 0.9mi, 1mi … 20mi,
/// >20mi, >30mi, >40mi, >50mi, >75mi, >100mi, >150mi, >200mi.
const STEP_BOUNDS: [f64; 43] = [
    7.62, 15.24, 30.48, 60.96, 91.44, 121.92, 152.4,
    321.8688, 482.8032, 643.7376, 804.672, 965.6064, 1126.5408, 1287.4752, 1448.4096,
    1609.344, 3218.688, 4828.032, 6437.376, 8046.72, 9656.064, 11265.408, 12874.752,
    14484.096, 16093.44, 17702.784, 19312.128, 20921.472, 22530.816, 24140.16,
    25749.504, 27358.848, 28968.192, 30577.536, 32186.88, 48280.32, 64373.76,
    80467.2, 120700.8, 160934.4, 241401.6, 321868.8, f64::MAX,
];

/// The HUD token for each band (same order as `STEP_BOUNDS`).
const BAND_TOKENS: [&str; 43] = [
    "25ft", "50ft", "100ft", "200ft", "300ft", "400ft", "500ft",
    "0.2mi", "0.3mi", "0.4mi", "0.5mi", "0.6mi", "0.7mi", "0.8mi", "0.9mi",
    "1mi", "2mi", "3mi", "4mi", "5mi", "6mi", "7mi", "8mi", "9mi", "10mi",
    "11mi", "12mi", "13mi", "14mi", "15mi", "16mi", "17mi", "18mi", "19mi",
    "20mi", ">20mi", ">30mi", ">40mi", ">50mi", ">75mi", ">100mi", ">150mi",
    ">200mi",
];

/// Step band id for a distance (0 = <25ft … 42 = >200mi). The bridge
/// repaints (fresh TX index) only when the distance crosses into a new
/// band.
pub fn distance_step(meters: u32) -> u32 {
    let m = meters as f64;
    STEP_BOUNDS
        .iter()
        .position(|&b| m < b)
        .unwrap_or(STEP_BOUNDS.len() - 1) as u32
}

/// The distance token for the HUD: the STEP BAND VALUE (e.g. "250ft",
/// "0.3mi", ">200mi") — stable between repaints. Shares the exact band
/// lookup with `distance_step`, so the two can never disagree at a
/// threshold.
pub fn format_distance(meters: u32) -> String {
    BAND_TOKENS[distance_step(meters) as usize].to_string()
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
/// "Lincoln Pl     250ft". Over the cap: the label is cut from the
/// right (a trailing space left by the cut is trimmed, which may
/// lengthen the gap to keep the 20-char invariant) and the distance
/// follows with one space: "A Very Long Pla 50ft".
///
/// Returns None when the distance is zero (route start — no "0ft"
/// suffix; the caller keeps the plain road name). No label: the
/// right-aligned distance token alone.
pub fn format_combo(meters: u32, exit: Option<&str>, street: Option<&str>) -> Option<String> {
    if meters == 0 {
        return None;
    }
    let dist = format_distance(meters);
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
        // Wire distances are integer meters: the token switches at the
        // first integer meter at/above each bound.
        assert_eq!(format_distance(0), "25ft");
        assert_eq!(format_distance(7), "25ft");
        assert_eq!(format_distance(8), "50ft");
        assert_eq!(format_distance(15), "50ft");
        assert_eq!(format_distance(16), "100ft");
        assert_eq!(format_distance(30), "100ft");
        assert_eq!(format_distance(31), "200ft");
        assert_eq!(format_distance(60), "200ft");
        assert_eq!(format_distance(61), "300ft");
        assert_eq!(format_distance(91), "300ft");
        assert_eq!(format_distance(92), "400ft");
        assert_eq!(format_distance(121), "400ft");
        assert_eq!(format_distance(122), "500ft");
        assert_eq!(format_distance(152), "500ft");
        assert_eq!(format_distance(153), "0.2mi");
        assert_eq!(format_distance(321), "0.2mi");
        assert_eq!(format_distance(322), "0.3mi");
        assert_eq!(format_distance(804), "0.5mi");
        assert_eq!(format_distance(805), "0.6mi");
        assert_eq!(format_distance(1609), "1mi");
        assert_eq!(format_distance(1610), "2mi");
        assert_eq!(format_distance(16093), "10mi");
        assert_eq!(format_distance(16094), "11mi");
        assert_eq!(format_distance(32186), "20mi");
        assert_eq!(format_distance(32187), ">20mi");
        assert_eq!(format_distance(48280), ">20mi");
        assert_eq!(format_distance(48281), ">30mi");
        assert_eq!(format_distance(321868), ">150mi");
        assert_eq!(format_distance(321869), ">200mi");
        assert_eq!(format_distance(u32::MAX), ">200mi");
    }

    #[test]
    fn step_boundaries() {
        // Integer meters on both sides of the thresholds.
        assert_eq!(distance_step(0), 0); // <25ft
        assert_eq!(distance_step(7), 0);
        assert_eq!(distance_step(8), 1); // 50ft
        assert_eq!(distance_step(152), 6); // 500ft band
        assert_eq!(distance_step(153), 7); // 0.2mi band
        assert_eq!(distance_step(321), 7);
        assert_eq!(distance_step(322), 8); // 0.3mi
        assert_eq!(distance_step(32186), 34); // 20mi band
        assert_eq!(distance_step(32187), 35); // >20mi
        assert_eq!(distance_step(321868), 41); // >150mi band
        assert_eq!(distance_step(321869), 42); // >200mi
        assert_eq!(distance_step(u32::MAX), 42);
        // Token and step always agree (shared lookup).
        for m in [0u32, 7, 8, 152, 153, 321, 322, 1609, 1610, 32186, 32187, 321868, 321869] {
            assert_eq!(format_distance(m), BAND_TOKENS[distance_step(m) as usize]);
        }
    }

    #[test]
    fn combo_right_aligned_suffix() {
        // "Lincoln Pl" (10) + 5 spaces + "200ft" (5) = 20 (50 m is in
        // the 200ft band).
        assert_eq!(
            format_combo(50, None, Some("Lincoln Pl")),
            Some("Lincoln Pl     200ft".into())
        );
        // Exit label first, same suffix logic: "Ext 30" (6) + 9 spaces + "200ft".
        assert_eq!(
            format_combo(50, Some("Exit 30"), None),
            Some("Ext 30         200ft".into())
        );
        // Longest token: ">200mi" (6). "Some Street" (11) + 3 spaces + ">200mi".
        assert_eq!(
            format_combo(321869, None, Some("Some Street")),
            Some("Some Street   >200mi".into())
        );
        // Exit wins over the street name when both are present.
        // "Ext 12A" (7) + 8 spaces + "200ft" (5) = 20.
        assert_eq!(
            format_combo(50, Some("Exit 12A"), Some("I-80 West")),
            Some("Ext 12A        200ft".into())
        );
    }

    #[test]
    fn combo_truncates_label_one_space() {
        // 50ft (4): keep 15 of "A Very Long Place" => "A Very Long Pla".
        assert_eq!(
            format_combo(10, None, Some("A Very Long Place")),
            Some("A Very Long Pla 50ft".into())
        );
    }

    #[test]
    fn combo_truncation_on_space_trims_and_repads() {
        // Cut lands on a space: "A B C D E F G  " (15) -> trim -> 13,
        // gap grows to 3 spaces to keep the 20-char invariant.
        assert_eq!(
            format_combo(10, None, Some("A B C D E F G  H rest")),
            Some("A B C D E F G   50ft".into())
        );
    }

    #[test]
    fn combo_zero_distance_and_no_label() {
        // Route start (dist 0): no suffix — keep the plain name.
        assert_eq!(format_combo(0, Some("Exit 30"), Some("7th Ave")), None);
        // No label at all: right-aligned token alone (15 spaces + "500ft").
        assert_eq!(
            format_combo(152, None, None),
            Some(format!("{:>width$}", "500ft", width = HUD_MAX))
        );
        assert_eq!(
            format_combo(152, None, Some("   ")),
            Some(format!("{:>width$}", "500ft", width = HUD_MAX))
        );
        // Exact content (not just length): right alignment.
        assert_eq!(
            format_combo(3219, None, None).unwrap(),
            format!("{:>20}", "3mi")
        );
        // Empty/whitespace exit label falls through to the street name.
        // "Main St" (7) + 8 spaces + "200ft" (5) = 20.
        assert_eq!(
            format_combo(50, Some("  "), Some("Main St")),
            Some("Main St        200ft".into())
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
