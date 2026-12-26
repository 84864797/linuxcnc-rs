//! Typed preferences. ConfigParser owns sections, defaults and persistence.
use crate::json::Json;

pub fn convert(raw: &str, kind: &str) -> Option<Json> {
    let text = raw.trim();
    match kind {
        "bool" => match text.to_ascii_lowercase().as_str() {
            "1" | "yes" | "true" | "on" => Some(Json::Bool(true)),
            "0" | "no" | "false" | "off" => Some(Json::Bool(false)),
            _ => None,
        },
        "int" => text.parse::<i64>().ok()
            .filter(|v| v.unsigned_abs() < (1 << 53)).map(|v| Json::Num(v as f64)),
        "float" => text.parse::<f64>().ok().filter(|v| v.is_finite()).map(Json::Num),
        "str" => Some(Json::from_str(raw)),
        _ => None,
    }
}

#[test]
fn preference_types() {
    assert!(matches!(convert("Off", "bool"), Some(Json::Bool(false))));
    assert_eq!(convert("42", "int").unwrap().to_string(), "42.0");
    assert_eq!(convert(" 你好 ", "str").unwrap().as_str(), Some(" 你好 "));
    assert!(convert("9007199254740993", "int").is_none());
    assert!(convert("bad", "float").is_none());
}
