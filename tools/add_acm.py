"""Add disable_collisions to an SRDF from its URDF: every parent/child link pair, plus all pairs among the
links hanging off the wrist (the parent of the chain's tip link), so grippers do not start in self-collision."""
import itertools
import sys
import xml.etree.ElementTree as ET

urdf, srdf = sys.argv[1:3]
joints = [(j.find('parent').get('link'), j.find('child').get('link'))
          for j in ET.parse(urdf).getroot().iter('joint') if j.find('parent') is not None]
tree = ET.parse(srdf)
root = tree.getroot()
for el in root.findall('disable_collisions'):
    root.remove(el)
pairs = {tuple(sorted(p)) for p in joints}
chain = root.find('group/chain')
if chain is not None:
    children = {}
    parent_of = {c: p for p, c in joints}
    for p, c in joints:
        children.setdefault(p, []).append(c)
    wrist = parent_of.get(chain.get('tip_link'), chain.get('tip_link'))
    stack, sub = [wrist], []
    while stack:
        n = stack.pop()
        sub.append(n)
        stack += children.get(n, [])
    pairs |= {tuple(sorted(p)) for p in itertools.combinations(sub, 2)}
for a, b in sorted(pairs):
    ET.SubElement(root, 'disable_collisions', link1=a, link2=b, reason='Adjacent')
ET.indent(tree)
tree.write(srdf, xml_declaration=True, encoding='utf-8')
