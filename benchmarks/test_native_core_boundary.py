import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import audit_native_core as module


class BoundaryTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name)
        for name,text in [('upstream/TARE/src/core.cpp','native algorithm\n'),
                          ('overlay/src/core.cpp','native algorithm\n'),
                          ('tare_interface.patch','reviewed output patch\n')]:
            p=self.root/name;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(text)
        self.lock={'TARE':dict(original='upstream/TARE',adapted='overlay',folders=['src'],
            allowed_output_wiring_files=[],reviewed_output_source_sha256={},
            reviewed_patch_sha256=module.digest(self.root/'tare_interface.patch'))}
        self.save()
        self.file_patch=patch.object(module,'__file__',str(self.root/'audit_native_core.py'))
        self.file_patch.start();self.addCleanup(self.file_patch.stop)
        self.git_patch=patch.object(module.subprocess,'check_output',side_effect=lambda cmd,**kw:'' if 'status'in cmd else 'locked-commit\n')
        self.git_patch.start();self.addCleanup(self.git_patch.stop)

    def save(self):
        (self.root/'native_core_lock.json').write_text(json.dumps(self.lock))

    def test_identical_core_admitted(self):
        self.assertTrue(module.audit('TARE')['passed'])

    def test_core_edit_rejected(self):
        (self.root/'overlay/src/core.cpp').write_text('different selection rule\n')
        with self.assertRaisesRegex(RuntimeError,'Unexpected source change'):module.audit('TARE')

    def test_edit_inside_reviewed_output_file_rejected(self):
        p=self.root/'overlay/src/core.cpp';p.write_text('native algorithm\noutput\n')
        self.lock['TARE']['allowed_output_wiring_files']=['src/core.cpp']
        self.lock['TARE']['reviewed_output_source_sha256']={'src/core.cpp':module.digest(p)}
        self.save();p.write_text('different algorithm\noutput\n')
        with self.assertRaisesRegex(RuntimeError,'after review'):module.audit('TARE')

    def test_new_source_file_rejected(self):
        (self.root/'overlay/src/new_planner.cpp').write_text('new algorithm')
        with self.assertRaisesRegex(RuntimeError,'inventory'):module.audit('TARE')


if __name__=='__main__':unittest.main(verbosity=2)
