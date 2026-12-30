//! Strict JSON reader for the board interchange format. No runtime or build dependencies.
use std::collections::BTreeMap;
use std::fmt::Write;

pub type Result<T> = std::result::Result<T, String>;
#[derive(Debug)]
pub enum Json {
    Object(BTreeMap<String, Json>),
    Array(Vec<Json>),
    Text(String),
    Number(f64),
    Other,
}
impl Json {
    pub fn get(&self, key: &str) -> Option<&Self> {
        if let Self::Object(map) = self {
            map.get(key)
        } else {
            None
        }
    }
    pub fn text(&self) -> Result<&str> {
        match self {
            Self::Text(s) => Ok(s),
            _ => Err("expected string".into()),
        }
    }
    pub fn string(&self, key: &str, default: &str) -> Result<String> {
        self.get(key)
            .map_or_else(|| Ok(default.into()), |v| v.text().map(String::from))
    }
    pub fn number(&self, key: &str, default: f64) -> Result<f64> {
        match self.get(key) {
            None => Ok(default),
            Some(Self::Number(v)) => Ok(*v),
            Some(Self::Text(s)) => s
                .trim()
                .trim_end_matches("mm")
                .trim()
                .parse::<f64>()
                .ok()
                .filter(|n| n.is_finite())
                .ok_or_else(|| format!("invalid {key}")),
            _ => Err(format!("invalid {key}")),
        }
    }
    pub fn array(&self, key: &str) -> Result<&[Json]> {
        match self.get(key) {
            Some(Self::Array(a)) => Ok(a),
            None => Ok(&[]),
            _ => Err(format!("expected array: {key}")),
        }
    }
}
pub fn quote(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' | '\\' => {
                out.push('\\');
                out.push(c)
            }
            '\0'..='\x1f' => write!(out, "\\u{:04x}", c as u32).unwrap(),
            _ => out.push(c),
        }
    }
    out.push('"');
    out
}
struct Parser<'a>(&'a str);
pub fn parse(s: &str) -> Result<Json> {
    let mut p = Parser(s);
    let obj = p.value(0)?;
    p.space();
    if !p.0.is_empty() {
        return Err("trailing JSON data".into());
    }
    Ok(obj)
}
impl Parser<'_> {
    fn space(&mut self) {
        self.0 = self.0.trim_start_matches([' ', '\t', '\r', '\n']);
    }
    fn eat(&mut self, s: &str) -> bool {
        if let Some(t) = self.0.strip_prefix(s) {
            self.0 = t;
            true
        } else {
            false
        }
    }
    fn expect(&mut self, s: &str) -> Result<()> {
        self.eat(s)
            .then_some(())
            .ok_or_else(|| format!("expected {s}"))
    }
    fn hex(&mut self) -> Result<u32> {
        let s = self
            .0
            .get(..4)
            .filter(|s| s.bytes().all(|b| b.is_ascii_hexdigit()))
            .ok_or("invalid Unicode escape")?;
        self.0 = &self.0[4..];
        Ok(u32::from_str_radix(s, 16).unwrap())
    }
    fn string(&mut self) -> Result<String> {
        self.expect("\"")?;
        let mut out = String::new();
        loop {
            let c = self.0.chars().next().ok_or("unterminated string")?;
            self.0 = &self.0[c.len_utf8()..];
            match c {
                '"' => return Ok(out),
                '\\' => {
                    let e = self.0.chars().next().ok_or("missing escape")?;
                    self.0 = &self.0[e.len_utf8()..];
                    out.push(match e {
                        '"' | '\\' | '/' => e,
                        'n' => '\n',
                        't' => '\t',
                        'r' => '\r',
                        'b' => '\x08',
                        'f' => '\x0c',
                        'u' => {
                            let mut n = self.hex()?;
                            if (0xd800..=0xdbff).contains(&n) {
                                self.expect("\\u")?;
                                let low = self.hex()?;
                                if !(0xdc00..=0xdfff).contains(&low) {
                                    return Err("invalid surrogate pair".into());
                                }
                                n = 0x10000 + ((n - 0xd800) << 10) + low - 0xdc00;
                            }
                            char::from_u32(n).ok_or("invalid Unicode codepoint")?
                        }
                        _ => return Err("unknown escape".into()),
                    })
                }
                '\0'..='\x1f' => return Err("control character in string".into()),
                _ => out.push(c),
            }
        }
    }
    fn digits(&mut self) -> Result<()> {
        let n = self.0.bytes().take_while(u8::is_ascii_digit).count();
        if n == 0 {
            return Err("expected digit".into());
        }
        self.0 = &self.0[n..];
        Ok(())
    }
    fn value(&mut self, depth: u8) -> Result<Json> {
        if depth > 64 {
            return Err("JSON too deeply nested".into());
        }
        self.space();
        if self.eat("{") {
            let mut map = BTreeMap::new();
            self.space();
            if !self.eat("}") {
                loop {
                    self.space();
                    let k = self.string()?;
                    self.space();
                    self.expect(":")?;
                    if map.insert(k, self.value(depth + 1)?).is_some() {
                        return Err("duplicate JSON key".into());
                    }
                    self.space();
                    if self.eat("}") {
                        break;
                    }
                    self.expect(",")?;
                }
            }
            return Ok(Json::Object(map));
        }
        if self.eat("[") {
            let mut items = Vec::new();
            self.space();
            if !self.eat("]") {
                loop {
                    items.push(self.value(depth + 1)?);
                    self.space();
                    if self.eat("]") {
                        break;
                    }
                    self.expect(",")?;
                }
            }
            return Ok(Json::Array(items));
        }
        if self.0.starts_with('"') {
            return self.string().map(Json::Text);
        }
        if self.eat("true") || self.eat("false") || self.eat("null") {
            return Ok(Json::Other);
        }
        let start = self.0;
        self.eat("-");
        if !self.eat("0") {
            self.digits()?
        }
        if self.eat(".") {
            self.digits()?
        }
        if self.eat("e") || self.eat("E") {
            if !self.eat("+") {
                self.eat("-");
            }
            self.digits()?
        }
        start[..start.len() - self.0.len()]
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .map(Json::Number)
            .ok_or_else(|| "invalid number".into())
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn strict_json() {
        assert_eq!(parse(r#""\ud83d\ude80""#).unwrap().text().unwrap(), "🚀");
        for s in [
            "01",
            "[1,]",
            "1e",
            "1e999",
            "true!",
            "{\"x\":1,\"x\":2}",
            r#""\ud800""#,
        ] {
            assert!(parse(s).is_err());
        }
        let s = "a\n\"µ\\";
        assert_eq!(parse(&quote(s)).unwrap().text().unwrap(), s);
    }
}
