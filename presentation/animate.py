"""Add a fade transition to every slide, and click-by-click fade-in animations.

A shape whose name starts with "aN_" fades in on click N; shapes sharing N appear together.
Usage: python animate.py deck.pptx
"""
import re
import sys
import zipfile
from collections import defaultdict

from lxml import etree

P = "http://schemas.openxmlformats.org/presentationml/2006/main"
NS = {"p": P, "a": "http://schemas.openxmlformats.org/drawingml/2006/main"}


def effect(ids, spid, first):
    """One fade-in effect for shape spid; ids is an id counter."""
    node = "clickEffect" if first else "withEffect"
    a, b, c = next(ids), next(ids), next(ids)
    return f'''<p:par><p:cTn id="{a}" presetID="10" presetClass="entr" presetSubtype="0" fill="hold" grpId="0" nodeType="{node}">
<p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>
<p:set><p:cBhvr><p:cTn id="{b}" dur="1" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst></p:cTn>
<p:tgtEl><p:spTgt spid="{spid}"/></p:tgtEl><p:attrNameLst><p:attrName>style.visibility</p:attrName></p:attrNameLst></p:cBhvr>
<p:to><p:strVal val="visible"/></p:to></p:set>
<p:animEffect transition="in" filter="fade"><p:cBhvr><p:cTn id="{c}" dur="500"/><p:tgtEl><p:spTgt spid="{spid}"/></p:tgtEl></p:cBhvr></p:animEffect>
</p:childTnLst></p:cTn></p:par>'''


def timing(clicks, text_shapes):
    counter = iter(range(3, 100000))
    ids = lambda: counter  # noqa: E731
    groups = []
    for n in sorted(clicks):
        outer, inner = next(counter), next(counter)
        effects = "".join(effect(ids(), spid, i == 0) for i, spid in enumerate(clicks[n]))
        groups.append(f'''<p:par><p:cTn id="{outer}" fill="hold"><p:stCondLst><p:cond delay="indefinite"/></p:stCondLst><p:childTnLst>
<p:par><p:cTn id="{inner}" fill="hold"><p:stCondLst><p:cond delay="0"/></p:stCondLst><p:childTnLst>{effects}</p:childTnLst></p:cTn></p:par>
</p:childTnLst></p:cTn></p:par>''')
    blds = "".join(f'<p:bldP spid="{s}" grpId="0" animBg="1"/>' for n in clicks for s in clicks[n] if s in text_shapes)
    bld = f"<p:bldLst>{blds}</p:bldLst>" if blds else ""
    return f'''<p:timing xmlns:p="{P}"><p:tnLst><p:par><p:cTn id="1" dur="indefinite" restart="never" nodeType="tmRoot"><p:childTnLst>
<p:seq concurrent="1" nextAc="seek"><p:cTn id="2" dur="indefinite" nodeType="mainSeq"><p:childTnLst>{"".join(groups)}</p:childTnLst></p:cTn>
<p:prevCondLst><p:cond evt="onPrev" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:prevCondLst>
<p:nextCondLst><p:cond evt="onNext" delay="0"><p:tgtEl><p:sldTgt/></p:tgtEl></p:cond></p:nextCondLst></p:seq>
</p:childTnLst></p:cTn></p:par></p:tnLst>{bld}</p:timing>'''


def process(xml):
    root = etree.fromstring(xml)
    for old in root.findall("p:transition", NS) + root.findall("p:timing", NS):
        root.remove(old)
    clicks, text_shapes = defaultdict(list), set()
    for cnv in root.iter(f"{{{P}}}cNvPr"):
        m = re.match(r"a(\d+)_", cnv.get("name", ""))
        if not m:
            continue
        spid = cnv.get("id")
        clicks[int(m.group(1))].append(spid)
        shape = cnv.getparent().getparent()
        if shape.tag == f"{{{P}}}sp" and shape.find("p:txBody", NS) is not None:
            text_shapes.add(spid)
    anchor = root.find("p:clrMapOvr", NS)
    pos = list(root).index(anchor) + 1 if anchor is not None else len(root)
    root.insert(pos, etree.fromstring(f'<p:transition xmlns:p="{P}" spd="med"><p:fade/></p:transition>'))
    if clicks:
        root.insert(pos + 1, etree.fromstring(timing(clicks, text_shapes)))
    return etree.tostring(root, xml_declaration=True, encoding="UTF-8", standalone=True), sum(map(len, clicks.values()))


def main(path):
    with zipfile.ZipFile(path) as z:
        items = [(i, z.read(i.filename)) for i in z.infolist()]
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for info, data in items:
            if re.fullmatch(r"ppt/slides/slide\d+\.xml", info.filename):
                data, n = process(data)
                print(f"{info.filename}: {n} animated shapes")
            z.writestr(info, data)


if __name__ == "__main__":
    main(sys.argv[1])
