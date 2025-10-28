#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import re
import argparse
from pathlib import Path
import sys
import pandas as pd

ROW_RE = re.compile(
    r'^\s*\[(?P<algo>[A-Za-z]+)\]\s+'
    r'best=(?P<best>-?\d+(?:\.\d+)?)\s+'
    r'mean=(?P<mean>-?\d+(?:\.\d+)?)\s+'
    r'worst=(?P<worst>-?\d+(?:\.\d+)?)\s+'
    r'std=(?P<std>-?\d+(?:\.\d+)?)\s*$'
)
HEADER_RE = re.compile(r'^\s*([^\[\]\s].*?)\s*$')

def parse_text(text: str):
    wyniki = []
    current_header = None
    run_counters = {}  # licznik runów per nagłówek

    for line in text.splitlines():
        s = line.strip()
        if not s:
            continue

        m_row = ROW_RE.match(s)
        if m_row:
            key = current_header
            run_counters[key] = run_counters.get(key, 0) + 1
            wyniki.append({
                "nagłówek": current_header,
                "nr runa": run_counters[key],
                "best(wartość)": float(m_row.group('best')),
                "worst(wartość)": float(m_row.group('worst')),
                "mean(wartość)": float(m_row.group('mean')),
                "std(wartość)": float(m_row.group('std')),
            })
            continue

        m_hdr = HEADER_RE.match(s)
        if m_hdr and not s.startswith('['):
            current_header = m_hdr.group(1)
            run_counters.setdefault(current_header, 0)

    return wyniki

def main():
    ap = argparse.ArgumentParser(description="Parsowanie logów SA/GA do XLSX (zachowuje kolejność wejściową).")
    ap.add_argument("input", nargs="?", default=None, help="Plik wejściowy z logami. Domyślnie: dane.txt jeśli istnieje, inaczej STDIN.")
    ap.add_argument("-o", "--output", default="wyniki.xlsx", help="Plik wyjściowy .xlsx (domyślnie: wyniki.xlsx)")
    args = ap.parse_args()

    if args.input:
        src_path = Path(args.input)
        if not src_path.exists():
            sys.exit(f"Nie znaleziono pliku: {src_path}")
        text = src_path.read_text(encoding="utf-8")
    else:
        default_path = Path("dane.txt")
        if default_path.exists():
            text = default_path.read_text(encoding="utf-8")
        else:
            print("Brak pliku 'dane.txt' i brak argumentu pliku – wczytuję z STDIN. "
                  "Zakończ Ctrl+D (Linux/macOS) lub Ctrl+Z, Enter (Windows).", file=sys.stderr)
            text = sys.stdin.read()

    rows = parse_text(text)
    if not rows:
        sys.exit("Nie znaleziono danych do zapisania (sprawdź format wejścia).")

    # Uwaga: brak sortowania – kolejność jak w pliku.
    df = pd.DataFrame(rows, columns=[
        "nagłówek",
        "nr runa",
        "best(wartość)",
        "worst(wartość)",
        "mean(wartość)",
        "std(wartość)"
    ])

    df.to_excel(args.output, index=False)
    print(f"OK — zapisano {len(df)} wierszy do: {Path(args.output).resolve()}")

if __name__ == "__main__":
    main()
