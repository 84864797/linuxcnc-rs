//! Differential equivalence tests for GMOCCAPY UI layout / helper logic
//! against the 40 golden cases from the unmodified Python implementation.

use gmoccapy::json::Json;
use gmoccapy::layout::call_layout;
use std::path::PathBuf;

fn eq(a: &Json, b: &Json) -> bool {
    match (a, b) {
        (Json::Null, Json::Null) => true,
        (Json::Bool(x), Json::Bool(y)) => x == y,
        (Json::Num(x), Json::Num(y)) => (x - y).abs() <= 1e-12,
        (Json::Str(x), Json::Str(y)) => x == y,
        (Json::Arr(x), Json::Arr(y)) => x.len() == y.len() && x.iter().zip(y).all(|(p, q)| eq(p, q)),
        (Json::Obj(x), Json::Obj(y)) => {
            x.len() == y.len()
                && x.iter().all(|(k, v)| {
                    y.iter().find(|(k2, _)| k == k2).map(|(_, v2)| eq(v, v2)).unwrap_or(false)
                })
        }
        _ => false,
    }
}

fn field<'a>(obj: &'a Json, key: &str) -> &'a Json {
    match obj {
        Json::Obj(items) => items.iter().find(|(k, _)| k == key)
            .map(|(_, v)| v).unwrap_or(&Json::Null),
        _ => &Json::Null,
    }
}

fn obj(pairs: Vec<(&str, Json)>) -> Json {
    Json::Obj(pairs.into_iter().map(|(k, v)| (k.to_owned(), v)).collect())
}

fn dict_from_json(j: &Json) -> Json {
    match j {
        Json::Obj(items) => Json::Obj(items.iter().map(|(k, v)| (k.clone(), v.clone())).collect()),
        _ => Json::Obj(Vec::new()),
    }
}

#[test]
fn layout_matches_python() {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/reference_layout.json");
    let text = std::fs::read_to_string(path).unwrap();
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../..").canonicalize().unwrap();
    let quoted = Json::from_str(repo.to_str().unwrap()).to_string();
    let text = text.replace("@ROOT@", &quoted[1..quoted.len()-1]);
    let cases = Json::parse(&text).unwrap();
    let mut checked = 0usize;
    for c in match cases { Json::Arr(v) => v, _ => panic!() } {
        let name = field(&c, "name").as_str().unwrap().to_owned();
        let input = match field(&c, "input") { Json::Arr(v) => v.clone(), _ => panic!() };
        let results: Vec<(&str, Json, Json)> = match name.as_str() {
            "joint_lookup" => {
                let s = obj(vec![
                    ("dic", dict_from_json(&input[2])),
                    ("double", input[1].clone()),
                    ("value", input[0].clone()),
                    ("all_homed", input[3].clone()),
                    ("motion_mode", input[4].clone()),
                    ("button_name", Json::Str(format!("{}+", input[0].as_str().unwrap()))),
                ]);
                vec![
                    ("get_joint_from_joint_axis_dic",
                     call_layout("get_joint_from_joint_axis_dic", &s),
                     field(&c, "get_joint_from_joint_axis_dic").clone()),
                    ("get_jog_mode",
                     call_layout("get_jog_mode", &s),
                     field(&c, "get_jog_mode").clone()),
                    ("get_joint_no_or_axis_index",
                     call_layout("get_joint_no_or_axis_index", &s),
                     field(&c, "get_joint_no_or_axis_index").clone()),
                ]
            }
            "joint_index" => vec![(
                "get_joint_no_or_axis_index",
                call_layout("get_joint_no_or_axis_index", &obj(vec![
                    ("dic", dict_from_json(&Json::Obj(vec![("0".to_owned(), Json::Str("x".into()))]))),
                    ("double", Json::Arr(vec![])),
                    ("all_homed", Json::Bool(true)),
                    ("motion_mode", Json::Num(1.0)),
                    ("button_name", input[0].clone()),
                ])),
                field(&c, "result").clone(),
            )],
            "dro_order" => vec![(
                "get_dro_order",
                call_layout("get_dro_order", &obj(vec![("keys", input[0].clone())])),
                field(&c, "result").clone(),
            )],
            "arrange_jog_button" => vec![(
                "arrange_jog_button",
                call_layout("arrange_jog_button", &obj(vec![
                    ("axis_list", input[0].clone()),
                    ("lathe_mode", input[1].clone()),
                    ("dro_count", input[2].clone()),
                    ("button_names", input[3].clone()),
                ])),
                field(&c, "result").clone(),
            )],
            "arrange_jog_button_by_axis" => vec![(
                "arrange_jog_button_by_axis",
                call_layout("arrange_jog_button_by_axis", &obj(vec![
                    ("dro_count", input[0].clone()),
                    ("button_names", input[1].clone()),
                ])),
                field(&c, "result").clone(),
            )],
            "arrange_joint_button" => vec![(
                "arrange_joint_button",
                call_layout("arrange_joint_button", &obj(vec![("joints", input[0].clone())])),
                field(&c, "result").clone(),
            )],
            "rgba_color" => vec![(
                "rgba_color",
                call_layout("rgba_color", &obj(vec![("color", input[0].clone())])),
                field(&c, "result").clone(),
            )],
            "find_valid_icon_themes" => vec![(
                "find_valid_icon_themes",
                call_layout("find_valid_icon_themes", &obj(vec![("paths", input[0].clone())])),
                field(&c, "result").clone(),
            )],
            _ => panic!("unknown case {}", name),
        };
        for (method, got, want) in results {
            assert!(eq(&got, &want), "{} / {}: rust={} python={}",
                name, method, got.to_string(), want.to_string());
            checked += 1;
        }
    }
    assert_eq!(checked, 50);
}
