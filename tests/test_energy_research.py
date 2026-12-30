import csv
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest
from xml.etree import ElementTree

from aerox_core.energy_research.__main__ import save
from aerox_core.energy_research.experiment import (
    LABEL, Prediction, evaluate, interval_radius, run_experiment, score,
)
from aerox_core.energy_research.regression import MODELS, Predictors
from aerox_core.energy_research.simulation import check_groups, generate_dataset


class EnergyResearchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.study = run_experiment((7,))
        cls.rows = cls.study.samples

    def test_reproducibility_and_disjoint_groups(self):
        self.assertEqual(self.rows, generate_dataset(7))
        self.assertNotEqual(self.rows[0].simulated_wh, generate_dataset(8)[0].simulated_wh)
        self.assertEqual(self.study.report["splits"], {"train": 320, "calibration": 81, "test": 81})
        check_groups(self.rows)
        with self.assertRaisesRegex(ValueError, "leaks"):
            check_groups(self.rows + (replace(self.rows[0], split="test"),))
        with self.assertRaises(ValueError):
            run_experiment((7, 7))

    def test_training_and_calibration_ignore_test_targets(self):
        with self.assertRaises(ValueError):
            Predictors.fit(self.rows)
        perturbed = tuple(replace(r, simulated_wh=1) if r.split == "test" else r for r in self.rows)
        fit, points, radii = evaluate(perturbed)
        self.assertEqual(fit, self.study.fits[0])
        self.assertEqual(radii, self.study.report["trials"][0]["interval_radius_wh"])
        self.assertEqual([p.predicted_wh for p in points], [p.predicted_wh for p in self.study.predictions])

    def test_regression_has_no_analytical_input_and_hybrid_adds_residual(self):
        fit = self.study.fits[0]
        mission = self.rows[-1].mission
        low, high = fit.predict(mission, 10), fit.predict(mission, 30)
        self.assertEqual(low["regression"], high["regression"])
        self.assertAlmostEqual(high["hybrid"] - low["hybrid"], 20)
        self.assertEqual(high["analytical"], 30)

    def test_metrics_rank_and_zero_denominator(self):
        self.assertEqual(interval_radius(list(range(-9, 0))), 9)
        with self.assertRaises(ValueError):
            interval_radius([1])
        row = self.rows[-1]
        result = score([Prediction(replace(row, simulated_wh=4), "test", 2, 1, 3),
                        Prediction(replace(row, simulated_wh=0), "test", 2, 0, 4)])
        self.assertEqual((result["mae_wh"], result["rmse_wh"]), (2, 2))
        self.assertEqual((result["coverage"], result["underprediction_rate"]), (0.5, 0.5))
        self.assertEqual((result["mape_pct"], result["relative_count"]), (50, 1))

    def test_all_three_models_share_test_groups(self):
        for name in MODELS:
            groups = self.study.report["by_group"][name]
            self.assertEqual(groups.keys(), {"route", "weather", "payload_kg", "scenario"})
            self.assertEqual(groups["weather"]["cold_windy"]["count"], 27)
            self.assertEqual(self.study.report["scores"][name]["count"], 81)
            self.assertIsNone(self.study.report["across_seeds"][name]["mae_wh"]["ci95_normal_approx"])

    def test_report_and_plots_are_readable_and_never_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory) / "results"
            save(self.study, folder)
            with self.assertRaises(FileExistsError):
                save(self.study, folder)
            self.assertEqual(json.loads((folder / "report.json").read_text())["label"], LABEL)
            for filename, count in (("missions.csv", 482), ("predictions.csv", 243)):
                with (folder / filename).open() as stream:
                    self.assertEqual(len(list(csv.DictReader(stream))), count)
            for axis in ("distance_m", "payload_kg"):
                chart = ElementTree.parse(folder / f"energy_vs_{axis}.svg")
                self.assertEqual(len(chart.findall(".//{*}polyline")), 3)
                self.assertIn(LABEL, "".join(chart.getroot().itertext()))
