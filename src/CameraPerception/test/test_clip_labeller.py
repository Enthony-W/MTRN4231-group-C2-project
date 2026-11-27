"""Tests for the CLIP labelling step (clip_labeller.py), with a stand-in
model so no torch / download is needed.

Run:  python3 -m pytest test/test_clip_labeller.py -q

What matters most: CLIP may change a part's LABEL, but never where it is.
A screw's centre, rotated box (direction) and head always come from the
classical edge measurements.
"""
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
sys.path.insert(0, os.path.dirname(__file__))
from fastener_detector import clip_labeller  # noqa: E402
from fastener_detector.classifier import (  # noqa: E402
    ClassifierParams, Detection, FastenerClassifier, HEX_BOLT, HEX_SCREW,
    OTHER, WASHER)
from test_classifier import make_paper_scene  # noqa: E402

LABELS = [HEX_SCREW, HEX_BOLT, WASHER, OTHER]


class FakeClip:
    """Stand-in for ClipModel: answers from a list (in the order the parts
    are asked about), or the same answer for every part."""

    labels = LABELS

    def __init__(self, answers=None, always=None):
        self.answers = list(answers or [])
        self.always = always
        self.calls = []

    def probs(self, crops):
        self.calls.append(len(crops))
        rows = []
        for i in range(len(crops)):
            label, conf = self.always or self.answers[i]
            row = np.full(len(LABELS), (1.0 - conf) / (len(LABELS) - 1))
            row[LABELS.index(label)] = conf
            rows.append(row)
        return np.array(rows)


@pytest.fixture
def clip_on(monkeypatch):
    monkeypatch.delenv(clip_labeller.DISABLE_ENV, raising=False)


def rect_det(label, cx, cy, length, width, angle, score=0.9):
    box = cv2.boxPoints(((cx, cy), (length, width), angle)).astype(np.int32)
    cnt = box.reshape(-1, 1, 2)
    rot = box if label == HEX_SCREW else None
    return Detection(label, score, cv2.boundingRect(cnt), cnt, rot,
                     {'head': [float(box[0][0]), float(box[0][1])]}
                     if label == HEX_SCREW else {})


def blank():
    return np.full((400, 600, 3), 200, np.uint8)


def params(**kw):
    return ClassifierParams(**kw)


# ---------------------------------------------------------------------- #
def test_confident_clip_relabels_but_keeps_geometry():
    nut = rect_det(HEX_BOLT, 300, 200, 60, 60, 0)
    before = (nut.bbox, nut.center, nut.contour.copy())
    out = clip_labeller.relabel([nut], blank(), params(clip_min_conf=0.6),
                                FastenerClassifier(params()),
                                FakeClip(always=(WASHER, 0.9)))
    assert [d.label for d in out] == [WASHER]
    d = out[0]
    assert d.bbox == before[0] and d.center == before[1]
    assert np.array_equal(d.contour, before[2])
    assert d.info['classical_label'] == HEX_BOLT
    assert d.info['clip_label'] == WASHER and d.info['clip_conf'] == 0.9


def test_unsure_clip_keeps_classical_label():
    nut = rect_det(HEX_BOLT, 300, 200, 60, 60, 0, score=0.7)
    out = clip_labeller.relabel([nut], blank(), params(clip_min_conf=0.6),
                                FastenerClassifier(params()),
                                FakeClip(always=(WASHER, 0.4)))
    assert out[0].label == HEX_BOLT and out[0].score == 0.7


def test_screw_keeps_its_edge_box_and_head_when_clip_agrees():
    s = rect_det(HEX_SCREW, 300, 200, 300, 30, 25)
    box, head, centre = s.rotated_box.copy(), list(s.info['head']), s.center
    out = clip_labeller.relabel([s], blank(), params(),
                                FastenerClassifier(params()),
                                FakeClip(always=(HEX_SCREW, 0.95)))
    d = out[0]
    assert d.label == HEX_SCREW
    assert np.array_equal(d.rotated_box, box)      # untouched
    assert d.info['head'] == head and d.center == centre


def test_part_clip_calls_a_screw_gets_box_from_its_edges():
    """A part the rules called a nut, that CLIP says is a screw: its
    direction comes from its own outline (minAreaRect), as classical
    screws' do - CLIP gives no position or angle."""
    d = rect_det(HEX_BOLT, 300, 200, 200, 40, 30)
    centre = d.center
    out = clip_labeller.relabel([d], blank(), params(),
                                FastenerClassifier(params()),
                                FakeClip(always=(HEX_SCREW, 0.9)))
    d = out[0]
    assert d.label == HEX_SCREW and d.center == centre
    expect = cv2.boxPoints(cv2.minAreaRect(d.contour)).astype(np.int32)
    assert np.array_equal(d.rotated_box, expect)


def test_screw_relabelled_as_washer_loses_screw_geometry():
    s = rect_det(HEX_SCREW, 300, 200, 300, 30, 25)
    out = clip_labeller.relabel([s], blank(), params(),
                                FastenerClassifier(params()),
                                FakeClip(always=(WASHER, 0.9)))
    assert out[0].label == WASHER
    assert out[0].rotated_box is None and 'head' not in out[0].info


def test_rescue_other_only_when_very_sure():
    junk = rect_det(OTHER, 100, 100, 50, 50, 0, score=0.2)
    junk2 = rect_det(OTHER, 400, 300, 50, 50, 0, score=0.2)
    p = params(clip_rescue_other=True, clip_rescue_min_conf=0.8)
    out = clip_labeller.relabel(
        [junk, junk2], blank(), p, FastenerClassifier(p),
        FakeClip(answers=[(WASHER, 0.85), (WASHER, 0.7)]))
    assert [d.label for d in out] == [WASHER]
    assert out[0] is junk and out[0].score == 0.85


def test_other_inside_a_known_part_is_not_asked_about():
    washer = rect_det(WASHER, 300, 200, 120, 120, 0)
    piece = rect_det(OTHER, 300, 200, 30, 30, 0, score=0.2)
    fake = FakeClip(always=(WASHER, 0.9))
    p = params()
    out = clip_labeller.relabel([washer, piece], blank(), p,
                                FastenerClassifier(p), fake)
    assert fake.calls == [1] and len(out) == 1


def test_not_a_fastener_dropped_only_when_asked():
    for drop, n in ((False, 1), (True, 0)):
        p = params(clip_drop_non_fasteners=drop)
        nut = rect_det(HEX_BOLT, 300, 200, 60, 60, 0)
        out = clip_labeller.relabel([nut], blank(), p, FastenerClassifier(p),
                                    FakeClip(always=(OTHER, 0.9)))
        assert len(out) == n


def test_crop_is_square_and_masks_neighbours():
    img = blank()
    cv2.rectangle(img, (100, 100), (160, 160), (50, 50, 50), -1)   # part
    cv2.rectangle(img, (175, 100), (190, 160), (0, 0, 255), -1)    # neighbour
    cnt = np.array([[100, 100], [160, 100], [160, 160], [100, 160]],
                   np.int32).reshape(-1, 1, 2)
    masked = clip_labeller.crop_part(img, cnt, 0.3, True)
    plain = clip_labeller.crop_part(img, cnt, 0.3, False)
    assert masked.shape[0] == masked.shape[1]
    red = lambda c: ((c[..., 0] > 200) & (c[..., 2] < 50)).sum()  # RGB
    assert red(plain) > 0 and red(masked) == 0
    # a part at the picture's edge still gives a full square
    edge = np.array([[0, 0], [40, 0], [40, 40], [0, 40]],
                    np.int32).reshape(-1, 1, 2)
    c = clip_labeller.crop_part(img, edge, 0.2, True)
    assert c.shape[0] == c.shape[1] > 40


# ---------------------------------------------------------------------- #
# through FastenerClassifier.detect
# ---------------------------------------------------------------------- #
def test_detect_with_clip_never_moves_screws(clip_on):
    """Whole pipeline on the synthetic lined-paper scene: CLIP agrees on
    everything; the screws' centres, boxes and heads are exactly the
    classical ones."""
    img = make_paper_scene(20)
    os.environ[clip_labeller.DISABLE_ENV] = '1'
    classical = FastenerClassifier(params()).detect(img)
    del os.environ[clip_labeller.DISABLE_ENV]
    labels = [d.label for d in classical]
    clf = FastenerClassifier(params(clip_model='fake-agree'))

    class Agree(FakeClip):
        def probs(self, crops):
            # agree with the classical label of each part, in order;
            # any extra ('other') blob gets a confident 'other'
            ans = [(lab, 0.95) for lab in labels]
            ans += [(OTHER, 0.95)] * (len(crops) - len(ans))
            self.answers = ans
            return super().probs(crops)

    clip_labeller.set_model('fake-agree', '', Agree())
    dets = clf.detect(img)
    assert sorted(d.label for d in dets) == sorted(labels)
    cs = [d for d in classical if d.label == HEX_SCREW]
    ds = [d for d in dets if d.label == HEX_SCREW]
    assert len(cs) == len(ds) == 2
    for a, b in zip(sorted(cs, key=lambda d: d.center),
                    sorted(ds, key=lambda d: d.center)):
        assert a.center == b.center
        assert np.array_equal(a.rotated_box, b.rotated_box)
        assert a.info.get('head') == b.info.get('head')
    assert all('clip_label' in d.info for d in dets)


def test_detect_without_model_is_classical(clip_on):
    img = make_paper_scene(45)
    os.environ[clip_labeller.DISABLE_ENV] = '1'
    classical = FastenerClassifier(params()).detect(img)
    del os.environ[clip_labeller.DISABLE_ENV]
    clip_labeller.set_model('missing-model', '', RuntimeError('no model'))
    dets = FastenerClassifier(params(clip_model='missing-model')).detect(img)
    assert sorted(d.label for d in dets) == sorted(d.label for d in classical)
    assert sorted(d.center for d in dets) == \
        sorted(d.center for d in classical)


def test_env_switch_turns_clip_off(monkeypatch):
    monkeypatch.setenv(clip_labeller.DISABLE_ENV, '1')
    assert not FastenerClassifier(params(clip_enabled=True)).clip_active
    monkeypatch.delenv(clip_labeller.DISABLE_ENV)
    assert FastenerClassifier(params(clip_enabled=True)).clip_active
    assert not FastenerClassifier(params(clip_enabled=False)).clip_active
