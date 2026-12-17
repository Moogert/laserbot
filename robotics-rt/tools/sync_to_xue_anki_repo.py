#!/usr/bin/env python3
"""
Exports LaserBot's HSK-1 Chinese vocabulary + Mandarin MP3 audio into a
`Moogert/anki_deck` (`xue-anki-export/v1`) repository without disturbing the
existing HSK 3.0 decks in `decks.json`, `cards.jsonl`, `audio/`, and `manifest.json`.
"""
import asyncio
import datetime
import hashlib
import json
import os
import re
import shutil
import sys

sys.path.insert(0, os.path.dirname(__file__))
import gen_chinese_anki_deck as gcad  # noqa: E402

LASERBOT_DECK_ID   = "d1842907312"
LASERBOT_DECK_NAME = "LaserBot Engineering (HSK 1 + Presentation)"

TONE_CHARS = {
    "ā": 1, "á": 2, "ǎ": 3, "à": 4,
    "ō": 1, "ó": 2, "ǒ": 3, "ò": 4,
    "ē": 1, "é": 2, "ě": 3, "è": 4,
    "ī": 1, "í": 2, "ǐ": 3, "ì": 4,
    "ū": 1, "ú": 2, "ǔ": 3, "ù": 4,
    "ǖ": 1, "ǘ": 2, "ǚ": 3, "ǜ": 4,
}


def detect_tone(syllable: str) -> int:
    for ch in syllable.lower():
        if ch in TONE_CHARS:
            return TONE_CHARS[ch]
    return 5


def pinyin_to_syllables(py: str):
    """Split a Pinyin string into Xue Cards `[{t, tone}, ...]` tokens."""
    # Strip punctuation and split whitespace/hyphens
    cleaned = re.sub(r"[，。！？、；：“”‘’（）()\[\],.!?;:/]+", " ", py)
    out = []
    for tok in cleaned.split():
        if not tok:
            continue
        out.append({"t": tok, "tone": detect_tone(tok)})
    return out if out else [{"t": py.strip(), "tone": 5}]


def sync_to_repo(md_path: str, target_repo: str, audio_cache: str):
    items = gcad.parse_markdown_vocab(md_path)
    media_map = asyncio.run(gcad.synthesize_all_audio(items, audio_cache))

    # Deduplicate identically to gen_chinese_anki_deck.py
    unique_items = []
    seen = set()
    for sec, tag, en, zh, py, hook in items:
        if (en, zh) in seen:
            continue
        seen.add((en, zh))
        unique_items.append((sec, tag, en, zh, py, hook))

    audio_dir = os.path.join(target_repo, "audio")
    os.makedirs(audio_dir, exist_ok=True)

    # Copy MP3s using 40-char SHA1 hex filenames matching xue-anki-export/v1
    new_cards = []
    for idx, (sec, tag, en, zh, py, hook) in enumerate(unique_items):
        _, src_mp3 = media_map[zh]
        with open(src_mp3, "rb") as f:
            mp3_bytes = f.read()
        sha_name = hashlib.sha1(mp3_bytes).hexdigest() + ".mp3"
        dst_mp3 = os.path.join(audio_dir, sha_name)
        if not os.path.exists(dst_mp3):
            shutil.copy2(src_mp3, dst_mp3)

        meaning_str = f"{en}"
        if hook and hook != "Spoken Phrase (HSK-1 Frame)":
            meaning_str = f"{en} — [{hook}]"
        else:
            meaning_str = f"{en} — [{sec}]"

        card_id = f"c1842907312{idx + 1:03d}"
        new_cards.append({
            "id": card_id,
            "deck": LASERBOT_DECK_ID,
            "word": zh,
            "alt": "",
            "syllables": pinyin_to_syllables(py),
            "meanings": [meaning_str],
            "audio": sha_name,
        })

    # Merge into cards.jsonl (preserve all non-LaserBot cards, replace any prior LaserBot cards)
    cards_path = os.path.join(target_repo, "cards.jsonl")
    preserved_lines = []
    if os.path.exists(cards_path):
        with open(cards_path, "r", encoding="utf-8") as f:
            for ln in f:
                s = ln.strip()
                if not s:
                    continue
                obj = json.loads(s)
                if obj.get("deck") != LASERBOT_DECK_ID:
                    preserved_lines.append(s)

    with open(cards_path, "w", encoding="utf-8", newline="\n") as f:
        for ln in preserved_lines:
            f.write(ln + "\n")
        for nc in new_cards:
            f.write(json.dumps(nc, ensure_ascii=False, separators=(",", ":")) + "\n")

    # Merge into decks.json
    decks_path = os.path.join(target_repo, "decks.json")
    with open(decks_path, "r", encoding="utf-8") as f:
        decks_doc = json.load(f)
    decks_list = [d for d in decks_doc.get("decks", []) if d.get("id") != LASERBOT_DECK_ID]
    decks_list.append({
        "id": LASERBOT_DECK_ID,
        "name": LASERBOT_DECK_NAME,
        "cardCount": len(new_cards),
    })
    decks_doc["decks"] = decks_list
    with open(decks_path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(decks_doc, f, indent=2, ensure_ascii=False)
        f.write("\n")

    total_cards = len(preserved_lines) + len(new_cards)
    audio_count = len([n for n in os.listdir(audio_dir) if n.endswith(".mp3")])
    now_iso = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
    rev = hashlib.sha1(f"{total_cards}|{audio_count}|{now_iso}".encode("utf-8")).hexdigest()[:16]

    manifest_path = os.path.join(target_repo, "manifest.json")
    manifest = {
        "schema": "xue-anki-export/v1",
        "revision": rev,
        "generatedAt": now_iso,
        "decks": len(decks_list),
        "cards": total_cards,
        "audioClips": audio_count,
        "dataFiles": ["decks.json", "cards.jsonl"],
        "audioDirectory": "audio",
    }
    with open(manifest_path, "w", encoding="utf-8", newline="\n") as f:
        json.dump(manifest, f, indent=2, ensure_ascii=False)
        f.write("\n")

    # Update README.md counts & deck list cleanly
    readme_path = os.path.join(target_repo, "README.md")
    if os.path.exists(readme_path):
        with open(readme_path, "r", encoding="utf-8") as f:
            rm = f.read()
        rm = re.sub(r"\*\*[\d,]+ cards\*\* across \*\*\d+ decks\*\*",
                    f"**{total_cards:,} cards** across **{len(decks_list)} decks**", rm)
        rm = re.sub(r"\*\*[\d,]+ Mandarin pronunciation recordings\*\*",
                    f"**{audio_count:,} Mandarin pronunciation recordings**", rm)
        rm = re.sub(r"- Revision: `[^`]+`", f"- Revision: `{rev}`", rm)
        rm = re.sub(r"- Generated: [^\n]+", f"- Generated: {now_iso}", rm)
        lb_line = f"- {LASERBOT_DECK_NAME} — {len(new_cards)} cards"
        if LASERBOT_DECK_NAME in rm:
            rm = re.sub(rf"- {re.escape(LASERBOT_DECK_NAME)} — \d+ cards", lb_line, rm)
        else:
            rm = rm.replace("## Format", f"{lb_line}\n\n## Format")
        with open(readme_path, "w", encoding="utf-8", newline="\n") as f:
            f.write(rm)

    print(f"[XUE-SYNC] Merged {len(new_cards)} LaserBot cards ({total_cards} total across {len(decks_list)} decks, {audio_count} audio clips, rev={rev})")


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    md_in = os.path.join(repo_root, "docs", "LaserBot_Chinese_Vocabulary_HSK1.md")
    target = sys.argv[1]
    cache  = sys.argv[2]
    sync_to_repo(md_in, target, cache)
