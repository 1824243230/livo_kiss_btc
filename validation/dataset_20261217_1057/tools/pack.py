#!/usr/bin/python3
"""Archive the evidence without embedding the original bags or the archive itself."""
import hashlib
import zipfile
from pathlib import Path
root=Path(__file__).resolve().parents[1]
archive=root/'experiment.zip'
manifest=root/'SHA256SUMS'
signature=root/'experiment.zip.sha256'
def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for chunk in iter(lambda:f.read(1024*1024),b''):
            h.update(chunk)
    return h.hexdigest()
files=sorted(p for p in root.rglob('*') if p.is_file() and p not in (archive,manifest,signature) and '__pycache__' not in p.parts)
manifest.write_text(''.join(f'{digest(p)}  {p.relative_to(root)}\n' for p in files))
with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED,compresslevel=2) as z:
    for p in [manifest]+files:
        z.write(p,str(p.relative_to(root.parent)))
with zipfile.ZipFile(archive) as z:
    if z.testzip() is not None or len(z.namelist())!=len(files)+1:
        raise RuntimeError('invalid archive')
signature.write_text(digest(archive)+'  '+archive.name+'\n')
print('ZIP verified',len(files)+1,'files',archive.stat().st_size,'bytes')
