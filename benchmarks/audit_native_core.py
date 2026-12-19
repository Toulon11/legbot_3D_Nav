#!/usr/bin/env python3
"""Reject unreviewed changes to locked baseline algorithm source."""
import ast
import hashlib
import json
from pathlib import Path
import subprocess


def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def audit(method):
    root=Path(__file__).resolve().parent
    lock=json.loads((root/'native_core_lock.json').read_text())[method]
    original=root/lock['original'];adapted=root/lock['adapted']
    upstream=root/'upstream'/method
    if subprocess.check_output(['git','-C',str(upstream),'status','--porcelain'],text=True).strip():
        raise RuntimeError('Modified upstream: '+method)
    if digest(root/(method.lower()+'_interface.patch'))!=lock['reviewed_patch_sha256']:
        raise RuntimeError('Patch differs from reviewed transport-only boundary: '+method)
    changed=[];same=0;original_files=set();adapted_files=set()
    for base,inventory in ((original,original_files),(adapted,adapted_files)):
        for folder in lock['folders']:
            for path in (base/folder).rglob('*'):
                if path.is_file() and path.suffix in ('.py','.cpp','.h','.hpp','.inc'):
                    inventory.add(str(path.relative_to(base)))
    if original_files!=adapted_files:raise RuntimeError('Source inventory differs: '+method)
    for rel in sorted(original_files):
        if digest(original/rel)==digest(adapted/rel):same+=1
        else:changed.append(rel)
    if changed!=lock['allowed_output_wiring_files']:
        raise RuntimeError('Unexpected source change: '+method+str(changed))
    for rel,expected in lock['reviewed_output_source_sha256'].items():
        if digest(adapted/rel)!=expected:
            raise RuntimeError('Output-wiring source changed after review: '+method+'/'+rel)
    if method=='HPHS':
        def methods(path):
            cls=next(n for n in ast.parse(path.read_text()).body if isinstance(n,ast.ClassDef)and n.name=='Explorer')
            return {n.name:ast.dump(n,include_attributes=False)for n in cls.body if isinstance(n,ast.FunctionDef)}
        before,after=methods(original/'scripts/explorer.py'),methods(adapted/'scripts/explorer.py')
        for name in before.keys()|after.keys():
            if name not in ('__init__','path_callback','run') and before.get(name)!=after.get(name):
                raise RuntimeError('HPHS core method changed: '+name)
    return dict(method=method,boundary='native_core_v1',passed=True,
        identical_source_files=same,reviewed_output_wiring_files=changed,
        upstream_commit=subprocess.check_output(['git','-C',str(upstream),'rev-parse','HEAD'],text=True).strip(),
        source_digest=hashlib.sha256(json.dumps({r:digest(adapted/r)for r in sorted(adapted_files)},sort_keys=True).encode()).hexdigest(),
        reviewed_patch_sha256=lock['reviewed_patch_sha256'],
        caveat='Native sensor assumptions retained; common EGO execution and disclosed native parameter configuration are adaptations.')


if __name__=='__main__':
    print(json.dumps([audit(m)for m in ('TARE','FAEL','HPHS')],indent=2))
