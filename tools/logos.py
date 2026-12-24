"""Writes the Ronin logo (docs/logo): crescent crest and visor, with the name beside it. SVG and PNG, for light and dark pages."""
from pathlib import Path

import cairosvg

OUT = Path(__file__).resolve().parent.parent / "docs" / "logo"
GOLD = "#e0a526"
INK = {"light": "#1f2b61", "dark": "#ffffff"}      # name of the page background: colour of the logo

for page, ink in INK.items():
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 238 84" role="img"><title>Ronin</title>
<path d="M8 24A22 22 0 0 0 52 24A29 29 0 0 1 8 24Z" fill="{GOLD}"/><rect x="7" y="52" width="46" height="19" rx="9.5" fill="{ink}"/>
<g transform="translate(62 6)" fill="none" stroke="{ink}" stroke-width="7" stroke-linecap="round" stroke-linejoin="round">
<path d="M16 61V31M16 43A12 12 0 0 1 29 31"/><circle cx="55" cy="46" r="15"/><path d="M84 61V31M84 44A12 12 0 0 1 108 44V61"/><path d="M125 61V31"/><path d="M142 61V31M142 44A12 12 0 0 1 166 44V61"/></g></svg>'''
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / f"ronin_logo_on_{page}.svg").write_text(svg)
    cairosvg.svg2png(svg.encode(), write_to=str(OUT / f"ronin_logo_on_{page}.png"), output_width=1600)
