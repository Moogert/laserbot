#!/usr/bin/env python3
"""
Generates a native Anki (.apkg) flashcard deck directly from
`docs/LaserBot_Chinese_Vocabulary_HSK1.md` with embedded Mandarin neural
TTS audio (.mp3 via edge-tts) so the Markdown guide and Anki deck stay
100% synchronized.

Each vocabulary item & presentation phrase creates two cards:
  1. Speak (EN -> ZH): Recall spoken Pinyin & characters + hear Mandarin audio on flip
  2. Read  (ZH -> EN): Recognize Simplified Chinese characters + hear Mandarin audio on flip
"""
import asyncio
import hashlib
import html
import os
import re
import sys
import tempfile
import genanki

try:
    import edge_tts
except ImportError:
    edge_tts = None

MODEL_ID = 1842907311
DECK_ID  = 1842907312
TTS_VOICE = "zh-CN-XiaoxiaoNeural"
TTS_RATE  = "-10%"  # Slightly slower for crisp HSK-1 tone clarity

CARD_CSS = """
.card {
  font-family: "Segoe UI", "PingFang SC", "Microsoft YaHei", sans-serif;
  font-size: 18px;
  text-align: center;
  color: #e6edf3;
  background-color: #0d1117;
  padding: 20px;
}
.tag-pill {
  display: inline-block;
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  color: #58a6ff;
  background: #161b22;
  border: 1px solid #30363d;
  border-radius: 999px;
  padding: 3px 10px;
  margin-bottom: 14px;
}
.prompt-en { font-size: 23px; font-weight: 700; color: #f0f6fc; margin: 10px 0; }
.hanzi     { font-size: 36px; font-weight: 700; color: #7ee787; margin: 8px 0; }
.pinyin    { font-size: 21px; font-weight: 600; color: #f2cc60; margin: 6px 0; font-family: Consolas, monospace; }
.hook      { font-size: 14px; color: #94a3b8; margin-top: 12px; line-height: 1.5; }
hr { border: none; border-top: 1px solid #30363d; margin: 14px auto; width: 80%; }
"""


def strip_md(text: str) -> str:
    text = text.replace("**", "").replace("`", "").strip()
    return re.sub(r"\s+", " ", text)


def parse_markdown_vocab(md_path: str):
    """Parse markdown tables and numbered phrase pairs into structured cards."""
    with open(md_path, "r", encoding="utf-8") as f:
        lines = [ln.rstrip("\r\n") for ln in f]

    items = []
    section = "General"
    sec_tag = "laserbot::general"

    def update_section(heading: str):
        nonlocal section, sec_tag
        section = strip_md(heading.lstrip("# "))
        slug = re.sub(r"[^a-z0-9]+", "_", section.lower()).strip("_")[:36]
        sec_tag = f"laserbot::{slug}"

    i = 0
    while i < len(lines):
        ln = lines[i].strip()
        if ln.startswith("## ") or ln.startswith("### "):
            update_section(ln)
            i += 1
            continue

        # Parse Markdown table rows
        if ln.startswith("|") and ln.endswith("|"):
            cells = [c.strip() for c in ln.strip("|").split("|")]
            if len(cells) >= 3 and not all(set(c) <= set("-: ") for c in cells):
                header_l = cells[0].lower()
                if header_l in ("hsk 1 word", "english", "written spec"):
                    i += 1
                    continue

                if "Bridge" in section and len(cells) >= 4:
                    # | HSK 1 Word | Pinyin | Everyday | LaserBot |
                    items.append((section, sec_tag, f"{strip_md(cells[2])} -> {strip_md(cells[3])}",
                                  strip_md(cells[0]), strip_md(cells[1]), f"Everyday: {strip_md(cells[2])}"))
                elif "Numbers, Units" in section and len(cells) >= 4:
                    items.append((section, sec_tag, f"{strip_md(cells[0])} ({strip_md(cells[3])})",
                                  strip_md(cells[1]), strip_md(cells[2]), strip_md(cells[3])))
                elif len(cells) >= 4:
                    items.append((section, sec_tag, strip_md(cells[0]),
                                  strip_md(cells[1]), strip_md(cells[2]), strip_md(cells[3])))
            i += 1
            continue

        # Parse numbered presentation / shop-floor phrases:
        #   1. **"English"**
        #      - 中文
        #      - `pinyin`
        m = re.match(r'^\d+\.\s+\*\*"(.+?)"\*\*', ln)
        if m:
            en = strip_md(m.group(1))
            zh, py = "", ""
            if i + 1 < len(lines) and lines[i + 1].strip().startswith("- "):
                zh = strip_md(lines[i + 1].strip()[2:])
            if i + 2 < len(lines) and lines[i + 2].strip().startswith("- "):
                py = strip_md(lines[i + 2].strip()[2:])
            if zh and py:
                items.append((section, sec_tag, en, zh, py, "Spoken Phrase (HSK-1 Frame)"))
                i += 3
                continue
        i += 1

    return items


def clean_tts_text(zh: str) -> str:
    """Normalize slash-separated pairs and ellipsis for natural Mandarin TTS."""
    txt = zh.replace(" / ", "，").replace("/", "，")
    txt = txt.replace("……", "").replace("（", "，").replace("）", "")
    return re.sub(r"\s+", " ", txt).strip()


async def synthesize_all_audio(items, cache_dir: str, voice: str = TTS_VOICE, rate: str = TTS_RATE):
    """Generate cached MP3 files concurrently via edge-tts."""
    if edge_tts is None:
        raise RuntimeError("edge-tts is not installed. Run: python -m pip install edge-tts")
    os.makedirs(cache_dir, exist_ok=True)
    sem = asyncio.Semaphore(6)
    media_map = {}

    async def synth_one(zh_text: str):
        spoken = clean_tts_text(zh_text)
        digest = hashlib.sha1(f"{voice}|{rate}|{spoken}".encode("utf-8")).hexdigest()[:12]
        fname = f"laserbot_zh_{digest}.mp3"
        fpath = os.path.join(cache_dir, fname)
        if not os.path.exists(fpath) or os.path.getsize(fpath) < 256:
            async with sem:
                for attempt in range(3):
                    try:
                        comm = edge_tts.Communicate(spoken, voice=voice, rate=rate)
                        await comm.save(fpath)
                        break
                    except Exception:
                        if attempt == 2:
                            raise
                        await asyncio.sleep(0.5 * (attempt + 1))
        media_map[zh_text] = (fname, fpath)

    unique_zh = []
    seen = set()
    for _, _, _, zh, _, _ in items:
        if zh not in seen:
            seen.add(zh)
            unique_zh.append(zh)

    await asyncio.gather(*(synth_one(z) for z in unique_zh))
    return media_map


def build_apkg(md_path: str, out_apkg: str, with_audio: bool = True, audio_cache: str = "") -> int:
    items = parse_markdown_vocab(md_path)
    media_map = {}
    media_files = []
    if with_audio:
        cache_dir = audio_cache or os.path.join(tempfile.gettempdir(), "laserbot_anki_tts_cache")
        media_map = asyncio.run(synthesize_all_audio(items, cache_dir))
        media_files = sorted({fp for _, fp in media_map.values()})

    model = genanki.Model(
        MODEL_ID,
        "LaserBot HSK-1 Technical Bilingual",
        fields=[
            {"name": "Section"},
            {"name": "English"},
            {"name": "Hanzi"},
            {"name": "Pinyin"},
            {"name": "Breakdown"},
            {"name": "Audio"},
        ],
        templates=[
            {
                "name": "Speak (EN -> ZH)",
                "qfmt": '<div class="tag-pill">{{Section}}</div><div class="prompt-en">{{English}}</div>',
                "afmt": '{{FrontSide}}<hr><div class="hanzi">{{Hanzi}}</div><div class="pinyin">{{Pinyin}}</div><div style="margin:8px 0;">{{Audio}}</div><div class="hook">{{Breakdown}}</div>',
            },
            {
                "name": "Read (ZH -> EN)",
                "qfmt": '<div class="tag-pill">{{Section}}</div><div class="hanzi">{{Hanzi}}</div>',
                "afmt": '{{FrontSide}}<hr><div class="pinyin">{{Pinyin}}</div><div style="margin:8px 0;">{{Audio}}</div><div class="prompt-en">{{English}}</div><div class="hook">{{Breakdown}}</div>',
            },
        ],
        css=CARD_CSS,
    )

    deck = genanki.Deck(DECK_ID, "LaserBot Engineering Chinese (HSK 1 + Presentation)")
    seen = set()
    added = 0
    for sec, tag, en, zh, py, hook in items:
        key = (en, zh)
        if key in seen:
            continue
        seen.add(key)
        audio_tag = f"[sound:{media_map[zh][0]}]" if zh in media_map else ""
        note = genanki.Note(
            model=model,
            fields=[html.escape(sec), html.escape(en), html.escape(zh), html.escape(py), html.escape(hook), audio_tag],
            tags=[tag],
        )
        deck.add_note(note)
        added += 1

    os.makedirs(os.path.dirname(os.path.abspath(out_apkg)), exist_ok=True)
    pkg = genanki.Package(deck)
    pkg.media_files = media_files
    pkg.write_to_file(out_apkg)
    return added


if __name__ == "__main__":
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
    md_in    = sys.argv[1] if len(sys.argv) > 1 else os.path.join(repo_root, "docs", "LaserBot_Chinese_Vocabulary_HSK1.md")
    apkg_out = sys.argv[2] if len(sys.argv) > 2 else os.path.join(repo_root, "docs", "LaserBot_Chinese_HSK1_Presentation.apkg")
    cache_in = sys.argv[3] if len(sys.argv) > 3 else ""
    count = build_apkg(md_in, apkg_out, with_audio=True, audio_cache=cache_in)
    print(f"[ANKI] Built {count} bilingual notes ({count * 2} cards + Mandarin audio) -> {apkg_out} ({os.path.getsize(apkg_out):,} bytes)")
