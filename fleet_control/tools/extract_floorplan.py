#!/usr/bin/env python3
"""Extract a reviewed plan window as existing PDF vectors and a browser PNG."""

import argparse
import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

SVG = 'http://www.w3.org/2000/svg'
ET.register_namespace('', SVG)
ET.register_namespace('xlink', 'http://www.w3.org/1999/xlink')
RGB = re.compile(r'rgb\(\s*([\d.]+)%\s*,\s*([\d.]+)%\s*,\s*([\d.]+)%\s*\)')


def extract(pdf, page, crop, output, *, drop_color=False, drop_black=False, masks=()):
    x, y, width, height = crop
    output.parent.mkdir(parents=True, exist_ok=True)
    svg = output.with_suffix('.svg')
    png = output.with_suffix('.png')
    cmd = ['pdftocairo', '-svg', '-nocenter', '-f', str(page), '-l', str(page),
           '-x', str(x), '-y', str(y), '-W', str(width), '-H', str(height), str(pdf), '-']
    root = ET.fromstring(subprocess.check_output(cmd))
    for parent in root.iter():
        for child in list(parent):
            colors = [tuple(map(float, rgb)) for rgb in RGB.findall(child.get('style', ''))]
            overlay = any((drop_color and max(c)-min(c) > 20) or
                          (drop_black and c == (0, 0, 0)) for c in colors)
            if child.tag == f'{{{SVG}}}image' or overlay:
                parent.remove(child)
    root.set('viewBox', f'0 0 {width} {height}')
    root.set('width', str(width * 3))
    root.set('height', str(height * 3))
    for mx, my, mw, mh in masks:
        ET.SubElement(root, f'{{{SVG}}}rect', x=str(mx - x), y=str(my - y), width=str(mw),
                      height=str(mh), fill='white')
    ET.ElementTree(root).write(svg, encoding='utf-8', xml_declaration=True)
    subprocess.run(['convert', '-background', 'white', str(svg), '-alpha', 'remove',
                    '-strip', 'PNG24:' + str(png)], check=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('pdf', type=Path)
    p.add_argument('page', type=int, help='1-based')
    p.add_argument('output', type=Path, help='output basename')
    p.add_argument('--crop', nargs=4, required=True, type=int, metavar=('X', 'Y', 'W', 'H'),
                   help='PDF points from page top-left')
    p.add_argument('--mask', nargs=4, action='append', type=int, default=[],
                   metavar=('X', 'Y', 'W', 'H'), help='reviewed annotation-only rectangle in PDF points')
    p.add_argument('--drop-color', action='store_true', help='drop colored vector overlays after manual review')
    p.add_argument('--drop-black', action='store_true', help='drop pure-black markup only on reviewed sources')
    a = p.parse_args()
    if a.page < 1 or min(a.crop) < 0 or not all(a.crop[2:]) or max(a.crop[2:]) > 1365:
        p.error('invalid page or crop')
    extract(a.pdf, a.page, a.crop, a.output, drop_color=a.drop_color, drop_black=a.drop_black, masks=a.mask)


if __name__ == '__main__':
    main()
