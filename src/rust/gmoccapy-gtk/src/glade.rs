//! Minimal Glade XML scanner for object IDs, classes and declared signals.
//! Keeps the crate free of XML crates while preserving exact document order.

#[derive(Clone, Debug, PartialEq)]
pub struct GladeInfo {
    pub objects: Vec<(String, String)>, // (id, class)
    pub signals: Vec<(String, String, String)>, // (widget_id, signal_name, handler)
}

fn unescape(s: &str) -> String {
    s.replace("&lt;", "<").replace("&gt;", ">")
        .replace("&quot;", "\"").replace("&amp;", "&")
}

fn attr(tag: &str, name: &str) -> Option<String> {
    let needle = format!("{}=", name);
    let mut rest = tag;
    while let Some(pos) = rest.find(&needle) {
        let after = &rest[pos + needle.len()..];
        let after = after.trim_start();
        if let Some(quote) = after.chars().next() {
            if quote == '"' || quote == '\'' {
                if let Some(end) = after[1..].find(quote) {
                    return Some(unescape(&after[1..1 + end]));
                }
            }
        }
        rest = &rest[pos + needle.len()..];
    }
    None
}

pub fn parse_glade(text: &str) -> GladeInfo {
    let mut info = GladeInfo { objects: Vec::new(), signals: Vec::new() };
    let mut current_id: Option<String> = None;
    let mut i = 0;
    let bytes = text.as_bytes();
    while i < bytes.len() {
        if bytes[i] != b'<' { i += 1; continue; }
        let start = i;
        i += 1;
        let is_close = i < bytes.len() && bytes[i] == b'/';
        if is_close { i += 1; }
        while i < bytes.len() && bytes[i] != b'>' { i += 1; }
        let end = i;
        let tag = &text[start..end];
        if end < bytes.len() { i = end + 1; }
        if is_close {
            if tag.contains("</object") || tag.contains("/object") {
                current_id = None;
            }
            continue;
        }
        if tag.starts_with("<object") || tag.starts_with("<object ") {
            let id = attr(tag, "id");
            let class = attr(tag, "class").unwrap_or_default();
            if let Some(id) = id.clone() {
                info.objects.push((id.clone(), class));
                current_id = Some(id);
            }
        } else if tag.starts_with("<signal") || tag.starts_with("<signal ") {
            if let Some(ref wid) = current_id {
                if let (Some(name), Some(handler)) = (attr(tag, "name"), attr(tag, "handler")) {
                    info.signals.push((wid.clone(), name, handler));
                }
            }
        }
    }
    info
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn parse_sample() {
        let s = "<interface><object class=\"GtkWindow\" id=\"window1\">\
                 <signal name=\"destroy\" handler=\"on_destroy\"/>\
                 </object><object class=\"GtkButton\" id=\"b1\"/></interface>";
        let info = parse_glade(s);
        assert_eq!(info.objects, vec![("window1".into(), "GtkWindow".into()), ("b1".into(), "GtkButton".into())]);
        assert_eq!(info.signals, vec![("window1".into(), "destroy".into(), "on_destroy".into())]);
    }
}
