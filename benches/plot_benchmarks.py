"""Regenerate docs/images/replay-times.svg from the measured single-car benchmark."""

import json
from pathlib import Path
from statistics import median

DOCS = Path(__file__).resolve().parents[1] / "docs"
LABELS = {
    "winter": ("Winter Sprint", ""),
    "forward": ("Summer 1", "Full throttle"),
    "barrier": ("Summer 1", "Barrier contact"),
    "mixed": ("Summer 1", "Mixed controls"),
    "bank": ("High Bank", ""),
    "ramp": ("Ramp Gap", ""),
}


def plot(data):
    # Each tick is one simulated millisecond. Scale each replay to 1,000 ticks.
    rows = {row["name"]: row for row in data["results"]}
    points = []
    for name in data["single_car_drives"]:
        row = rows[name]
        original, bundled = (
            median(column) / (1000 * row["iterations"]) for column in zip(*row["pairs_ns"])
        )
        points.append((name, original, bundled))

    svg = ['''<svg xmlns="http://www.w3.org/2000/svg" width="1120" height="502" viewBox="0 0 1120 502" role="img" aria-labelledby="title desc">
  <title id="title">Compute time per second of simulated driving</title>
  <desc id="desc">Each line connects the original PolySim median in black to the PolySim+ median in orange. Lower is faster. Times in milliseconds on one Apple M2 thread.</desc>
  <rect width="1120" height="502" fill="#f5f4ee"/>
  <g font-family="Helvetica Neue, Helvetica, Arial, sans-serif" fill="#121417" font-size="21">
    <text x="40" y="55" font-size="32" font-weight="700" letter-spacing="-0.9">Time to simulate one second</text>
    <text x="41" y="88" fill="#515651">Median compute time in milliseconds · Lower is faster</text>
    <circle cx="727" cy="53" r="9"/>
    <text x="746" y="60" font-weight="600">Original PolySim</text>
    <circle cx="959" cy="53" r="9" fill="#ef5a16"/>
    <text x="978" y="60" font-weight="600">PolySim+</text>''']

    def y(ms):
        return 410 - 21 * ms

    for ms in range(0, 14, 3):
        stroke = "#898b85" if ms == 0 else "#dcddd6"
        svg.append(f'    <path d="M84 {y(ms)}H1080" stroke="{stroke}"/>')
        svg.append(f'    <text x="65" y="{y(ms)+7}" text-anchor="end" fill="#595f5e">{ms}</text>')

    for i, (name, original, bundled) in enumerate(points):
        track, variant = LABELS[name]
        label = f"{track} {variant}".strip()
        x = 167 + 166 * i
        svg.append(f'''    <g transform="translate({x} 0)">
      <title>{label} · {original:.2f} ms to {bundled:.2f} ms</title>
      <path d="M-26 {y(original):.2f}V{y(bundled):.2f}" stroke="#121417" stroke-width="17" stroke-linecap="round"/>
      <circle cx="-26" cy="{y(bundled):.2f}" r="10.5" fill="#ef5a16" stroke="#f5f4ee" stroke-width="3"/>
      <g font-size="23" font-weight="700" stroke="#f5f4ee" stroke-width="5" paint-order="stroke">
        <text x="-5" y="{y(original)+8:.2f}">{original:.2f}</text>
        <text x="-5" y="{y(bundled)+8:.2f}" fill="#b43b08">{bundled:.2f}</text>
      </g>
      <text y="448" text-anchor="middle" font-weight="600">{track}</text>''')
        if variant:
            svg.append(f'      <text y="476" font-size="19" text-anchor="middle" fill="#515651">{variant}</text>')
        svg.append('    </g>')
    svg.append('  </g>\n</svg>\n')
    return "\n".join(svg)


if __name__ == "__main__":
    data = json.loads((DOCS / "benchmarks/bundled-release.json").read_text(encoding="utf-8"))
    (DOCS / "images/replay-times.svg").write_text(plot(data), encoding="utf-8")
