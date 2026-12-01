#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Offline regression tests for final Pair-level / unique_scores PR protocol."""
import csv
import importlib.util
import os
import subprocess
import sys
import tempfile
import unittest

SCRIPT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'benchmark', 'vcf_lgd_benchmark', 'scripts', 'compute_pr_data.py'))
spec = importlib.util.spec_from_file_location('pr', SCRIPT)
pr = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pr)


class TestSinglePairProtocol(unittest.TestCase):
    def test_thresholds_gray_ties_and_full_recall(self):
        # One query can have multiple GT-positive matches. A higher gray score
        # does not turn either positive into a query-level false negative.
        scores = [(0.95, 1), (0.91, 1), (0.91, 0), (0.83, 1), (0.72, 0), (0.60, 0)]
        rows = pr.compute_pair_pr(scores, 2)
        self.assertEqual(len(rows), 5)
        self.assertEqual([r['threshold'] for r in rows], [.95, .91, .83, .72, .60])
        self.assertEqual((rows[1]['tp'], rows[1]['fp'], rows[1]['fn']), (2, 1, 1))
        self.assertEqual((rows[-1]['tp'], rows[-1]['fp'], rows[-1]['fn']), (3, 3, 0))
        self.assertEqual(rows[-1]['recall'], 1.0)
        self.assertEqual(pr.best_precision_at_recall(rows, 1.0)['precision'], .75)

    def test_gray_top1_does_not_block_positive_pair(self):
        rows = pr.compute_pair_pr([(0.82, 1), (0.2, 0)], 1)
        self.assertEqual(rows[0]['recall'], 1.0)
        self.assertEqual(rows[0]['precision'], 1.0)
        self.assertEqual(pr.best_recall_at_precision(rows, 1.0)['recall'], 1.0)

    def test_threshold_no_score_floor_and_all_zero_tie(self):
        rows = pr.compute_pair_pr([(0.0, 1), (0.0, 0), (-0.2, 0)], 0)
        self.assertEqual(len(rows), 2)
        self.assertEqual((rows[0]['tp'], rows[0]['fp'], rows[0]['fn']), (1, 1, 0))
        self.assertEqual(rows[-1]['recall'], 1.0)
        self.assertIsNone(pr.best_recall_at_precision(rows, 1.0))

    def test_from_csv_only_two_outputs_metrics_without_max_recall(self):
        with tempfile.TemporaryDirectory() as t:
            path = os.path.join(t, 'pairs.csv')
            with open(path, 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(['query_id','candidate_id','label','confidence'])
                w.writerows([[1,2,-1,.98],[1,3,1,.95],[1,4,0,.9],[2,3,1,.8],[2,5,0,.2]])
            labeled, ignored, score_col, queries, loops = pr.read_pairs(path, {'score_column':'confidence'})
            self.assertEqual((len(labeled), ignored, queries, loops), (4,1,2,2))
            rows = pr.compute_pair_pr(labeled, ignored)
            pr_path=os.path.join(t, 'curve.csv')
            metrics_path=os.path.join(t, 'metrics.csv')
            pr.write_pair_pr(rows, pr_path)
            pr.write_metrics(rows,labeled,ignored,metrics_path,{},score_col,
                             pr.read_descriptor_frame_stats(''),path,'',pr_path,queries,loops)
            with open(metrics_path) as f:
                data=next(csv.DictReader(f))
            self.assertEqual(data['eval_level'], 'pair_level')
            self.assertEqual(data['threshold_count'], '4')
            self.assertNotIn('max_top1_recall', data)
            self.assertNotIn('threshold_at_max_top1_recall', data)
            self.assertNotIn('query_pr_csv', data)
            self.assertEqual(rows[-1]['recall'],1.0)
            self.assertAlmostEqual(float(data['precision_at_100_recall']), 2.0/3.0)
            self.assertEqual(os.listdir(t).count('curve.csv'),1)


if __name__ == '__main__':
    unittest.main()
