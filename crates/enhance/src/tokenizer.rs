//! A small CLIP BPE tokenizer for short ASCII prompts, read from the
//! model's `vocab.json` and `merges.txt` (enough for "remove degradation";
//! saves pulling in the `tokenizers` crate).

use anyhow::{Context, Result, bail};
use std::collections::HashMap;
use std::path::Path;

const START: u32 = 49406;
const END: u32 = 49407;

/// Token ids for `text`, wrapped in start/end tokens and padded with the
/// tokenizer's pad token to `len`.
pub fn encode(dir: &Path, text: &str, len: usize) -> Result<Vec<u32>> {
    let vocab: HashMap<String, u32> =
        serde_json::from_slice(&std::fs::read(dir.join("vocab.json"))?).context("vocab.json")?;
    let merges = std::fs::read_to_string(dir.join("merges.txt"))?;
    let ranks: HashMap<(String, String), usize> = merges
        .lines()
        .skip(1)
        .filter_map(|l| l.split_once(' '))
        .enumerate()
        .map(|(i, (a, b))| ((a.to_string(), b.to_string()), i))
        .collect();
    let pad = pad_token(dir)
        .and_then(|p| vocab.get(&p).copied())
        .unwrap_or(END);

    let mut ids = vec![START];
    for word in words(text)? {
        for piece in bpe(&word, &ranks) {
            ids.push(
                *vocab
                    .get(&piece)
                    .with_context(|| format!("no token {piece}"))?,
            );
        }
    }
    ids.truncate(len - 1);
    ids.push(END);
    ids.resize(len, pad);
    Ok(ids)
}

fn pad_token(dir: &Path) -> Option<String> {
    let cfg: serde_json::Value =
        serde_json::from_slice(&std::fs::read(dir.join("tokenizer_config.json")).ok()?).ok()?;
    cfg["pad_token"].as_str().map(str::to_string)
}

/// Lower-cased words: runs of letters, single digits, runs of other marks.
fn words(text: &str) -> Result<Vec<String>> {
    if !text.is_ascii() {
        bail!("the prompt tokenizer only handles ASCII");
    }
    let mut out: Vec<String> = Vec::new();
    let mut last: Option<u8> = None;
    for c in text.to_ascii_lowercase().chars() {
        let class = if c.is_ascii_whitespace() {
            0
        } else if c.is_ascii_alphabetic() {
            1
        } else if c.is_ascii_digit() {
            2
        } else {
            3
        };
        if class == 0 {
            last = None;
            continue;
        }
        match out.last_mut() {
            Some(w) if last == Some(class) && class != 2 => w.push(c),
            _ => out.push(c.to_string()),
        }
        last = Some(class);
    }
    Ok(out)
}

/// Byte-pair merges of one word, lowest rank first; the last symbol carries
/// the end-of-word mark `</w>`.
fn bpe(word: &str, ranks: &HashMap<(String, String), usize>) -> Vec<String> {
    let mut parts: Vec<String> = word.chars().map(|c| c.to_string()).collect();
    if let Some(last) = parts.last_mut() {
        last.push_str("</w>");
    }
    loop {
        let best = parts
            .windows(2)
            .enumerate()
            .filter_map(|(i, p)| ranks.get(&(p[0].clone(), p[1].clone())).map(|r| (*r, i)))
            .min();
        let Some((_, i)) = best else { break };
        let joined = format!("{}{}", parts[i], parts[i + 1]);
        parts.splice(i..i + 2, [joined]);
    }
    parts
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn words_split_like_clip() {
        assert_eq!(
            words("Remove  degradation!").unwrap(),
            ["remove", "degradation", "!"]
        );
        assert_eq!(words("a12").unwrap(), ["a", "1", "2"]);
    }

    #[test]
    fn merges_apply_by_rank() {
        let ranks: HashMap<(String, String), usize> = [(("h", "i</w>"), 1), (("o", "h"), 0)]
            .into_iter()
            .map(|((a, b), r)| ((a.to_string(), b.to_string()), r))
            .collect();
        assert_eq!(bpe("ohi", &ranks), ["oh", "i</w>"]);
        assert_eq!(bpe("hi", &ranks), ["hi</w>"]);
    }

    /// With the real vocabulary (skipped when the model is not downloaded).
    #[test]
    fn the_prompt_tokens() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/models/difix/tokenizer");
        if !dir.exists() {
            return;
        }
        let ids = encode(&dir, "remove degradation", 77).unwrap();
        assert_eq!(&ids[..4], &[START, 9709, 44468, END]);
        assert_eq!(ids[4], 0, "padded with '!'");
        assert_eq!(ids.len(), 77);
    }
}
