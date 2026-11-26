//! HUD combo formatting (shared by the live bridge and the self-test).
//!
//! The A6 renders `after_maneuver_road_name` VERBATIM (any literal
//! string; the de/km locale does not normalize it — confirmed in-car).
//!
//! Format: `"<dist> <label>"` — distance FIRST, label after, ONE space
//! separator: "500ft Exit 30" / "2.0mi Ext 30" / "250ft Lincoln Pl".
//! Over the 20-char HUD cap: cut from the right (no ellipsis).

pub const HUD_MAX: usize = 20;

/// Display step bands — strictly ordered upper bounds in meters. Band i
/// covers [bounds[i-1], bounds[i]); band 0 covers [0, bounds[0]).
/// Steps: 50ft, 100ft, 250ft, 500ft, 0.5mi, 1mi, 2mi, 3mi, 4mi, 5mi,
/// 6mi, 7mi, 8mi, 9mi, 10mi, >10mi, >20mi, >30mi, >40mi, >50mi, >75mi,
/// >100mi, >150mi, >200mi.
const STEP_BOUNDS: [f64; 24] = [
    15.24, 30.48, 76.2, 152.4, 804.672, 1609.344, 3218.688, 4828.032, 6437.376, 8046.72, 9656.064,
    11265.408, 12874.752, 14484.096, 16093.44, 32186.88, 48280.32, 64373.76, 80467.2, 120700.8,
    160934.4, 241401.6, 321868.8, f64::MAX,
];

/// Step band id for a distance (0 = <50ft ... 23 = >200mi). The bridge
/// repaints (fresh TX index) only when the distance crosses into a new
/// band.
pub fn distance_step(meters: u32) -> u32 {
    let m = meters as f64;
    STEP_BOUNDS
        .iter()
        .position(|&b| m < b)
        .unwrap_or(STEP_BOUNDS.len() - 1) as u32
}

/// ft->mi display boundary: 0.5 mi = 804.672 m. Wire distances are
/// integer meters, so <= 804 m renders feet, >= 805 m renders miles.
const FT_MI_SPLIT: u32 = 804;

/// Distance token: integer feet below 0.5 mi ("50ft", "500ft",
/// "2638ft"), miles with one decimal at and above ("0.5mi", "3.2mi",
/// "12.5mi").
pub fn format_distance(meters: u32) -> String {
    if meters <= FT_MI_SPLIT {
        // ft = round(meters / 0.3048) = round(meters*10000/3048)
        let ft = (meters as u64 * 10_000 + 1_524) / 3_048;
        format!("{ft}ft")
    } else {
        // mi_tenths = round(meters / 160.9344) = round(meters*10000/1609344)
        let mi_tenths = (meters as u64 * 10_000 + 804_672) / 1_609_344;
        format!("{}.{}mi", mi_tenths / 10, mi_tenths % 10)
    }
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

/// HUD combo: `"<dist> <label>"` (distance first, ONE space separator).
/// `exit` wins over `street` when present. Returns None when the
/// distance is zero (route start — no "0ft" prefix) or there is no
/// label; the caller keeps the plain road name. Over HUD_MAX: cut from
/// the right (a trailing space left by the cut is trimmed).
pub fn format_combo(meters: u32, exit: Option<&str>, street: Option<&str>) -> Option<String> {
    if meters == 0 {
        return None;
    }
    let label = exit
        .map(format_exit_label)
        .filter(|l| !l.is_empty())
        .or_else(|| street.map(|s| s.trim().to_string()))
        .filter(|l| !l.is_empty())?;
    let mut text = format!("{} {}", format_distance(meters), label);
    if text.chars().count() > HUD_MAX {
        text = text.chars().take(HUD_MAX).collect();
        if text.ends_with(' ') {
            text.pop();
        }
    }
    Some(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distance_formatting() {
        // Feet: < 0.5 mi (<= 804 m), integer feet.
        assert_eq!(format_distance(0), "0ft");
        assert_eq!(format_distance(15), "49ft");
        assert_eq!(format_distance(16), "52ft");
        assert_eq!(format_distance(76), "249ft");
        assert_eq!(format_distance(77), "253ft");
        assert_eq!(format_distance(152), "499ft");
        assert_eq!(format_distance(153), "502ft");
        assert_eq!(format_distance(804), "2638ft");
        // Miles: >= 0.5 mi (>= 805 m), one decimal.
        assert_eq!(format_distance(805), "0.5mi");
        assert_eq!(format_distance(1609), "1.0mi");
        assert_eq!(format_distance(3210), "2.0mi");
        assert_eq!(format_distance(12500), "7.8mi");
        assert_eq!(format_distance(321869), "200.0mi");
    }

    #[test]
    fn step_boundaries() {
        // Integer meters on both sides of each threshold.
        assert_eq!(distance_step(0), 0); // <50ft
        assert_eq!(distance_step(15), 0);
        assert_eq!(distance_step(16), 1); // 100ft
        assert_eq!(distance_step(30), 1);
        assert_eq!(distance_step(31), 2); // 250ft
        assert_eq!(distance_step(76), 2);
        assert_eq!(distance_step(77), 3); // 500ft
        assert_eq!(distance_step(152), 3);
        assert_eq!(distance_step(153), 4); // 0.5mi
        assert_eq!(distance_step(804), 4);
        assert_eq!(distance_step(805), 5); // 1mi
        assert_eq!(distance_step(1609), 5);
        assert_eq!(distance_step(1610), 6); // 2mi
        assert_eq!(distance_step(16093), 14); // 10mi band
        assert_eq!(distance_step(16094), 15); // >10mi
        assert_eq!(distance_step(321868), 22); // >150mi band
        assert_eq!(distance_step(321869), 23); // >200mi
        assert_eq!(distance_step(321868_800), 23); // >200mi band
    }

    #[test]
    fn combo_distance_first() {
        assert_eq!(format_combo(3210, Some("Exit 30"), None), Some("2.0mi Ext 30".into()));
        assert_eq!(format_combo(76, None, Some("Lincoln Pl")), Some("249ft Lincoln Pl".into()));
        // Exit wins over the street name when both are present.
        assert_eq!(
            format_combo(76, Some("Exit 12A"), Some("I-80 West")),
            Some("249ft Ext 12A".into())
        );
    }

    #[test]
    fn combo_zero_distance_and_no_label() {
        // Route start (dist 0): no "0ft" prefix — keep the plain name.
        assert_eq!(format_combo(0, Some("Exit 30"), Some("7th Ave")), None);
        assert_eq!(format_combo(76, None, None), None);
        assert_eq!(format_combo(76, None, Some("   ")), None);
        // Empty/whitespace exit label falls through to the street name.
        assert_eq!(format_combo(76, Some("  "), Some("Main St")), Some("249ft Main St".into()));
    }

    #[test]
    fn combo_truncates_right_to_cap() {
        let out = format_combo(76, None, Some("A Very Long Street Name Indeed"));
        let name = out.as_deref().unwrap();
        assert!(name.chars().count() <= HUD_MAX);
        assert_eq!(name, "249ft A Very Long St");
    }

    #[test]
    fn combo_truncation_trims_trailing_space() {
        // The cut lands on the space before the last word: "…Long X Y"
        // -> "…Long X " -> "…Long X".
        let out = format_combo(76, None, Some("A Very Long X Y"));
        assert_eq!(out.as_deref(), Some("249ft A Very Long X"));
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
