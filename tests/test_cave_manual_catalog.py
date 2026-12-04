"""Synthetic unit tests for cave_manual_catalog helpers and archived-pair binding guards."""

from __future__ import annotations

import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from pointcloud_registration.cave_manual_catalog import display_cloud, import_archived_pairs, rgb_hex_coarse
from pointcloud_registration.io_utils import sha256_file


class ManualCatalogTests(unittest.TestCase):
    def test_rgb_hex_coarse_and_display_cloud_preserve_units_and_parent_rows(self):
        frame = {"origin_m": [1.0, 2.0, 3.0], "basis_columns_uvn": np.eye(3).tolist()}
        coarse_dtype = [("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")]
        coarse = np.zeros(3, dtype=coarse_dtype)
        coarse["x"] = [1.0, 1.1, 1.2]
        coarse["y"] = [2.0, 2.0, 2.0]
        coarse["z"] = [3.0, 3.0, 3.05]
        coarse["rgb"] = [0x010203, 0xAABBCC, 0xFF0010]
        self.assertEqual(rgb_hex_coarse(coarse), ["#010203", "#aabbcc", "#ff0010"])
        parent = np.array([100, 200, 300], dtype=np.int64)
        out_c = display_cloud(coarse, np.array([0, 2]), frame, coarse=True, parent=parent)
        self.assertEqual(out_c["original_rows"], [0, 2])
        self.assertEqual(out_c["parent_rows"], [100, 300])
        self.assertEqual(out_c["rgb_hex"], ["#010203", "#ff0010"])
        np.testing.assert_allclose(out_c["uvn_mm"][1], [200.0, 0.0, 50.0], atol=1e-3)

        fine_dtype = [("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("red", "u1"), ("green", "u1"), ("blue", "u1")]
        fine = np.zeros(2, dtype=fine_dtype)
        fine["x"] = [1000.0, 1100.0]
        fine["y"] = [2000.0, 2000.0]
        fine["z"] = [3000.0, 3020.0]
        fine["red"] = [10, 255]
        fine["green"] = [20, 0]
        fine["blue"] = [30, 16]
        out_f = display_cloud(fine, np.array([1]), frame, coarse=False)
        self.assertNotIn("parent_rows", out_f)
        self.assertEqual(out_f["rgb_hex"], ["#ff0010"])
        np.testing.assert_allclose(out_f["xyz_m"][0], [1.1, 2.0, 3.02], atol=1e-6)
        np.testing.assert_allclose(out_f["uvn_mm"][0], [100.0, 0.0, 20.0], atol=1e-3)

    def test_import_archived_pairs_refuses_tampered_receipt_or_recipe_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            src = root / "archive"
            out = root / "out"
            src.mkdir()
            out.mkdir()
            pair_path = src / "pairs.json"
            pair_obj = {
                "packet_id": "pkt_old",
                "point_catalog_sha256": "cat_sha",
                "binding": {"frozen_configuration_sha256": "placeholder"},
                "correspondences": [],
            }
            old_frozen_path = src / "frozen_configuration.json"
            old_frozen = {
                "recipe": {"k": 1},
                "source_recipe_sha256": "a",
                "selection_sha256": "b",
                "target_review_sha256": "c",
                "candidate_sha256": "d",
                "fine_input_sha256": "e",
                "prepared_artifact_sha256": {"coarse": "f", "fine": "g"},
            }
            old_frozen_path.write_text(json.dumps(old_frozen), encoding="utf-8")
            pair_obj["binding"]["frozen_configuration_sha256"] = sha256_file(old_frozen_path)
            pair_path.write_text(json.dumps(pair_obj), encoding="utf-8")
            pair_sha = sha256_file(pair_path)
            (src / "receipt.json").write_text(json.dumps({"sha256": "wrong_sha"}), encoding="utf-8")
            (src / "technical_validation.json").write_text(
                json.dumps(
                    {
                        "source_pairs_sha256": pair_sha,
                        "status": "technical_checks_passed_physical_correspondence_unverified",
                        "packet_id": "pkt_old",
                        "pair_count": 0,
                        "catalog_binding_original_rows_coordinates_parent_map_rows": "pass",
                        "input_and_prepared_hashes": "pass",
                    }
                ),
                encoding="utf-8",
            )
            with self.assertRaisesRegex(ValueError, "receipt hash mismatch"):
                import_archived_pairs(out, pair_path, {"packet_id": "pkt_new", "clouds": {}}, old_frozen, "stmt")

            (src / "receipt.json").write_text(json.dumps({"sha256": pair_sha}), encoding="utf-8")
            different_frozen = dict(old_frozen, recipe={"k": 2})
            with self.assertRaisesRegex(ValueError, "frozen recipes differ"):
                import_archived_pairs(out, pair_path, {"packet_id": "pkt_new", "clouds": {}}, different_frozen, "stmt")


if __name__ == "__main__":
    unittest.main()
