"""Index a staged dataset without touching the bags or creating aliases."""
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = json.loads((HERE/'data.json').read_text())

def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def lists(root):
    groups = ('train','val','negative','repeat','blind')
    names = [b for group in groups for b in DATA[group]]
    if len(set(names)) != len(names):
        raise ValueError('duplicate recording')
    for split in ('train','val'):
        files = []
        for bag in DATA[split]:
            folder = root/'yolo/images'/bag
            selected = sorted(p for p in folder.glob('*.png') if int(p.stem)%DATA['stride']==0)
            if not selected:
                raise ValueError(folder)
            for p in selected:
                label = root/'yolo/labels'/bag/(p.stem+'.txt')
                if not label.is_file() or (bag==DATA['background'] and label.read_text().strip()):
                    raise ValueError(label)
                files.append(str(p))
        yield split, '\n'.join(files)+'\n'

def prepare(root,target):
    files = dict(lists(root))
    target.mkdir()
    for name,content in files.items():
        (target/(name+'.txt')).write_text(content)
    (target/'mc.yaml').write_text(
        f'path: {target}\ntrain: {target}/train.txt\nval: {target}/val.txt\nnames:\n'
        + ''.join(f'  {i}: {kind}\n' for i,kind in enumerate(DATA['classes'])))

if __name__ == '__main__':
    import sys
    prepare(Path(sys.argv[1]).resolve(),Path(sys.argv[2]).resolve())
