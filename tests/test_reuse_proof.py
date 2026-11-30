#!/usr/bin/env python3
"""Offline checks of the proof that a board runs a recipe's image (tools/deploy.py board record, tools/px4build.py
needs_build). No PX4 or flight controller is used.

    <python with pymavlink> -B tests/test_reuse_proof.py
"""
import hashlib
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import deploy  # noqa: E402
import px4build  # noqa: E402

# Two recipes that differ only in their external modules: the FC reports the same identity for both.
IDENTITY = {'uid': 7, 'board_version': 1, 'git_hash_prefix': '0123456789', 'os_hash_prefix': ''}


class FakeRecipe:
    boot_file = logger_topics = None

    def __init__(self, folder, name, image_sha256):
        self.dir = self.repo = folder
        self.name = name
        self.image = folder / f'{name}.px4'
        self.firmware_info = {'embedded': {'git_hash': '0123456789abcdef'}, 'outputs': {'firmware': {'sha256': image_sha256}}}

    def expected_board_version(self):
        return 1

    def local_problems(self):
        return []


class BoardRecord(unittest.TestCase):
    def test_a_flash_that_did_not_finish_leaves_no_proof_of_the_old_image(self):
        for uploader in ("print('Uploaded in 1 s')", 'raise SystemExit(1)'):   # uploaded but never back; not uploaded
            with tempfile.TemporaryDirectory() as d:
                root = Path(d)
                (root / 'Tools').mkdir()
                (root / 'Tools' / 'px4_uploader.py').write_text(uploader)
                (root / '7.json').write_text(json.dumps({'uid': 7, 'recipe': 'A', 'image_sha256': 'AAAA'}))

                def tool(recipe):
                    t = deploy.Deploy.__new__(deploy.Deploy)
                    t.recipe, t.run = recipe, root
                    t.a = types.SimpleNamespace(px4_root=None, link='/dev/null')
                    t.fc = types.SimpleNamespace(close=lambda: None)
                    t.step = lambda *a, **k: None
                    t.connect = mock.Mock(side_effect=deploy.FCError('no PX4 heartbeat'))
                    return t

                with mock.patch.object(deploy, 'BOARDS', root), mock.patch.object(deploy.time, 'sleep'), \
                        mock.patch.object(px4build, 'needs_build', return_value=(False, 'current')), \
                        mock.patch.object(px4build, 'px4_root', return_value=root):
                    a = tool(FakeRecipe(root, 'A', 'AAAA'))
                    self.assertEqual(a.reuse_problems(IDENTITY), [])   # before: the board runs A, proven
                    with self.assertRaises(RuntimeError):
                        tool(FakeRecipe(root, 'B', 'BBBB')).flash({deploy.mavftp.BOOT_FILE: None}, 7)
                    self.assertTrue(a.reuse_problems(IDENTITY), 'A still counts as proven after a flash of B')


class Px4Lock(unittest.TestCase):
    def wanted(self, commit):
        with tempfile.TemporaryDirectory() as d:
            repo = Path(d)
            (repo / 'sim2hitl.lock').write_text('{}')
            (repo / 'recipe' / 'firmware').mkdir(parents=True)
            (repo / 'recipe' / 'firmware' / 'x.px4').write_bytes(b'image')
            (repo / 'recipe' / 'firmware' / 'firmware.json').write_text(json.dumps({
                'recipe': {'make_target': 't'}, 'px4': {'commit': commit},
                'outputs': {'firmware': {'file': 'x.px4', 'sha256': hashlib.sha256(b'image').hexdigest()}},
                'build': {'make_target': 't', 'px4_commit': commit, 'committer': px4build.DEFAULT_COMMITTER}}))
            return px4build.needs_build(repo, repo / 'recipe')

    def test_the_locked_px4_is_current(self):
        self.assertEqual(self.wanted(px4build.TOOLKIT_PX4['commit'])[0], False)

    def test_another_px4_is_not(self):   # the toolkit moved on; SITL would already fly the new PX4
        wanted, why = self.wanted('f' * 40)
        self.assertTrue(wanted)
        self.assertIn('PX4', why)


if __name__ == '__main__':
    unittest.main(verbosity=2)
