"""Freeze the 30 D12 tasks and only change the M4 offset and fallback policy."""
import json, shutil
from pathlib import Path
out=Path(__file__).resolve().parent
base=out.parent/'formal_d12_30'
protocol=json.loads((base/'protocol.json').read_text())
eps={f'eps_1e_{k}':10.**(-k) for k in range(3,7)}
protocol.update(methods=list(eps),epsilon_sweep=eps,fallback_seconds=0)
assert len(protocol['scenes'])==30
text=json.dumps(protocol,indent=2)+'\n'
path=out/'protocol.json'
if path.exists() and path.read_text()!=text:raise ValueError('Frozen protocol changed')
path.write_text(text)
for task in protocol['scenes']:
    folder=out/task['scene']
    folder.mkdir(exist_ok=True)
    for file in ['base.npz','audit.json']:
        src=base/folder.name/file
        if (folder/file).exists():
            assert src.read_bytes()==(folder/file).read_bytes()
        else:shutil.copyfile(src,folder/file)
