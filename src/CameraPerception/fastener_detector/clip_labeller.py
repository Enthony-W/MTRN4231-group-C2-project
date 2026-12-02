"""CLIP second opinion on WHAT each part is (screw, nut or washer).

The classical classifier (classifier.py) still does all the finding and
measuring: the outline of every part, a screw's rotated box (its direction)
and its head, worked out from the part's edges. CLIP only looks at a small
picture of each part and says which kind it is. Geometry is never moved
by CLIP, so a screw's pick centre and angle always come from the edge
method, whichever of the two gave the label.

How a label is decided (per part):
  * CLIP is at least ``clip_min_conf`` sure   -> CLIP's label
  * otherwise                                 -> the classical label stands
  * a blob the classical rules threw away ("other") is kept only when CLIP
    is at least ``clip_rescue_min_conf`` sure it is a fastener
  * CLIP sure it is NOT a fastener            -> dropped only with
    ``clip_drop_non_fasteners: true``
When CLIP turns a part into a screw, its rotated box and head are measured
from its edges as for any classical screw (FastenerClassifier._screw_head).

No training is needed: CLIP compares each picture with a few written
descriptions of each type ("zero-shot"). The text below can be edited.

Trained head (optional, ``clip_head``): written descriptions can't tell
this tray's hex nuts from its washers well, so a small classifier can be
trained on CLIP's picture fingerprints of checked examples
(tools/train_clip_head.py). With one loaded, the descriptions still say
how likely a part is NOT a fastener ('other'), and the trained classifier
shares the rest out between the types:
    P(other) = descriptions' P(other)
    P(type)  = (1 - P(other)) x trained classifier's P(type)
``clip_head: ""`` = descriptions only. A head that can't be read, or was
trained for another CLIP model, gives a warning and is not used.

Needs:  pip install torch transformers pillow
The model (~600 MB for ViT-B/32) is downloaded the first time it is used,
into ~/.cache/huggingface. For a lab PC with no internet, copy that folder
over, or set ``clip_model`` to a local folder made with
``CLIPModel.save_pretrained``. If torch / transformers or the model are
missing, a warning is printed once and the classical labels are used.

Set the environment variable FASTENER_DISABLE_CLIP=1 to switch it off
everywhere (the unit tests do this, so they test the classical rules).
"""
from __future__ import annotations

import logging
import os
import sys
import threading
from typing import Dict, List, Optional, Sequence, Tuple

import cv2
import numpy as np

log = logging.getLogger(__name__)

DISABLE_ENV = 'FASTENER_DISABLE_CLIP'

# label -> descriptions. Several phrasings per type are averaged ("prompt
# ensembling"), which is steadier than any single sentence. The keys must be
# the classifier's labels; 'other' = not a fastener.
PROMPTS: Dict[str, List[str]] = {
    'hex_screw': [
        'a close-up photo of a metal screw lying on paper',
        'a photo of a threaded screw seen from the side',
        'a photo of a hex socket cap screw',
        'a photo of a bolt with a head and a long threaded shaft',
    ],
    'hex_bolt': [            # the project calls hex nuts "hex bolts"
        'a close-up photo of a hexagonal metal nut',
        'a photo of a hex nut with a threaded hole in the middle',
        'a photo of a six-sided steel nut lying on paper',
        'a photo of a nyloc nut',
    ],
    'washer': [
        'a close-up photo of a flat metal washer',
        'a photo of a thin round metal ring with a hole in the middle',
        'a photo of a flat circular washer lying on paper',
    ],
    'other': [
        'a photo of a blank sheet of white paper',
        'a photo of a shadow on paper',
        'a photo of a pen line on paper',
        'a photo of a black and white square marker',
        'a photo of the edge of a sheet of paper',
    ],
}


def disabled_by_env() -> bool:
    return os.environ.get(DISABLE_ENV, '').strip().lower() in \
        ('1', 'true', 'yes', 'on')


def pick_device(want: str = '') -> str:
    import torch
    want = (want or '').strip()
    if want:
        return 'cuda:' + want if want.isdigit() else want
    if torch.cuda.is_available():
        return 'cuda'
    mps = getattr(torch.backends, 'mps', None)
    if mps is not None and mps.is_available():
        return 'mps'
    return 'cpu'


class ClipModel:
    """One CLIP model with the text side worked out once. Thread safe: the
    GUI runs one worker thread per camera and they share this."""

    def __init__(self, name: str, device: str = '',
                 prompts: Optional[Dict[str, List[str]]] = None,
                 head: str = ''):
        import torch
        from transformers import CLIPModel, CLIPProcessor
        self.torch = torch
        self.name = name
        self.device = pick_device(device)
        self.model = CLIPModel.from_pretrained(name).to(self.device).eval()
        self.proc = CLIPProcessor.from_pretrained(name)
        self.prompts = prompts or PROMPTS
        self.labels = list(self.prompts)
        self.lock = threading.Lock()
        with torch.no_grad():
            embs = []
            for lab in self.labels:
                t = self.proc(text=self.prompts[lab], return_tensors='pt',
                              padding=True).to(self.device)
                e = self._features(self.model.get_text_features(**t))
                e = e / e.norm(dim=-1, keepdim=True)
                e = e.mean(dim=0)
                embs.append(e / e.norm())
            self.text = torch.stack(embs)                 # (labels, dim)
        scale = getattr(self.model, 'logit_scale', None)
        self.scale = float(scale.exp().item()) if scale is not None else 100.0
        self.head = None
        if head:
            try:
                self.head = self._load_head(head)
            except Exception as e:                       # noqa: BLE001
                log.warning('CLIP trained head %s not used (%s: %s); using '
                            'the written descriptions only.',
                            head, type(e).__name__, e)

    def _load_head(self, path: str):
        """Read a head made by tools/train_clip_head.py. Returns (W, b,
        scale, columns): W (types, dim) and b (types,) as tensors, and
        columns = where each of its types is in self.labels."""
        z = np.load(path, allow_pickle=False)
        W, b = z['W'], z['b']
        types = [str(t) for t in z['labels']]
        made_for = str(z['clip_model']) if 'clip_model' in z else ''
        if made_for and made_for != self.name:
            raise ValueError(f'trained for {made_for}, not {self.name}: '
                             'train it again with --model')
        if W.shape != (len(types), self.text.shape[1]) or \
                b.shape != (len(types),):
            raise ValueError(f'W is {W.shape}, b is {b.shape}; expected '
                             f'({len(types)}, {self.text.shape[1]})')
        unknown = [t for t in types if t not in self.labels or t == 'other']
        if unknown:
            raise ValueError(f'labels {unknown} are not fastener types')
        if 'examples' in z:
            told = ', '.join(f'{t} {int(n)}' for t, n in zip(types, z['examples']))
            print(f'[fastener_detector] CLIP trained head {path} ({told} '
                  'examples)', file=sys.stderr, flush=True)
        t = self.torch
        return (t.tensor(W, device=self.device), t.tensor(b, device=self.device),
                float(z['scale']), [self.labels.index(x) for x in types])

    @staticmethod
    def _features(out):
        # transformers < 5 returns a tensor, newer ones may return an output
        # object holding it
        if hasattr(out, 'pooler_output') and not hasattr(out, 'norm'):
            out = out.pooler_output
        return out

    def probs(self, crops_rgb: Sequence[np.ndarray]) -> np.ndarray:
        """(n, len(labels)) probabilities, one row per RGB crop."""
        if not crops_rgb:
            return np.zeros((0, len(self.labels)))
        torch = self.torch
        with self.lock, torch.no_grad():
            inp = self.proc(images=list(crops_rgb), return_tensors='pt')
            inp = {k: v.to(self.device) for k, v in inp.items()}
            img = self._features(self.model.get_image_features(**inp))
            img = img / img.norm(dim=-1, keepdim=True)
            logits = self.scale * img @ self.text.T
            p = logits.softmax(dim=-1)
            if self.head is not None and 'other' in self.labels:
                W, b, scale, cols = self.head
                other = self.labels.index('other')
                not_part = p[:, other]
                types = (scale * img @ W.T.to(img.dtype) + b.to(img.dtype)) \
                    .softmax(dim=-1)
                p = torch.zeros_like(p)
                p[:, cols] = (1.0 - not_part)[:, None] * types
                p[:, other] = not_part
            return p.float().cpu().numpy()


def head_path(head: str) -> str:
    """Where classifier.clip_head points: "" = none, a bare name or relative
    path = in the config folder (next to camera_perception.yaml)."""
    head = os.path.expanduser(str(head or '').strip())
    if head and not os.path.isabs(head):
        from . import settings
        head = str(settings.config_path().parent / head)
    return head


# (model name, device, head) -> ClipModel, or the error it failed with (so
# a missing model is reported once, not on every frame). set_model() puts
# stand-ins under head ANY_HEAD: they answer whatever head is asked for.
_cache: Dict[Tuple[str, str, str], object] = {}
_cache_lock = threading.Lock()
ANY_HEAD = '*'


def get_model(name: str, device: str = '', head: str = '') -> Optional[ClipModel]:
    key = (str(name), str(device), head_path(head))
    with _cache_lock:
        stand_in = (str(name), str(device), ANY_HEAD)
        if stand_in in _cache:
            key = stand_in
        if key not in _cache:
            try:
                print(f'[fastener_detector] loading CLIP model {name} ...',
                      file=sys.stderr, flush=True)
                m = ClipModel(name, device, head=key[2])
                print(f'[fastener_detector] CLIP ready on {m.device}',
                      file=sys.stderr, flush=True)
                _cache[key] = m
            except Exception as e:                       # noqa: BLE001
                log.warning('CLIP not available (%s: %s); using the '
                            'classical labels only. pip install torch '
                            'transformers pillow, and check the model '
                            'name / internet for the first download.',
                            type(e).__name__, e)
                _cache[key] = e
        m = _cache[key]
    return None if isinstance(m, Exception) else m


def set_model(name: str, device: str, model) -> None:
    """Put a ready model (or a stand-in, in tests) into the cache. It is
    used for this model name and device whatever clip_head says."""
    with _cache_lock:
        _cache[(str(name), str(device), ANY_HEAD)] = model


def crop_part(bgr: np.ndarray, contour: np.ndarray, pad_frac: float = 0.2,
              mask_neighbours: bool = True) -> np.ndarray:
    """Square RGB picture of one part, padded so CLIP sees its whole
    outline. With mask_neighbours, everything outside the part's (convex)
    outline is filled with the background colour, so a neighbouring part in
    the same square can't change the answer. A washer's hole is inside its
    outline, so it stays visible."""
    h_img, w_img = bgr.shape[:2]
    x, y, w, h = cv2.boundingRect(contour)
    side = int(round(max(w, h) * (1.0 + 2.0 * pad_frac))) + 8
    cx, cy = x + w / 2.0, y + h / 2.0
    x0, y0 = int(round(cx - side / 2.0)), int(round(cy - side / 2.0))
    x1, y1 = x0 + side, y0 + side
    # pad the picture where the square runs off it
    pl, pt = max(0, -x0), max(0, -y0)
    pr, pb = max(0, x1 - w_img), max(0, y1 - h_img)
    crop = bgr[max(0, y0):min(h_img, y1), max(0, x0):min(w_img, x1)]
    if pl or pt or pr or pb:
        crop = cv2.copyMakeBorder(crop, pt, pb, pl, pr, cv2.BORDER_REPLICATE)
    if mask_neighbours:
        m = np.zeros(crop.shape[:2], np.uint8)
        hull = cv2.convexHull(contour.reshape(-1, 1, 2).astype(np.int32))
        cv2.fillPoly(m, [hull - (x0, y0)], 255)
        grow = max(3, int(round(0.08 * max(w, h))))
        m = cv2.dilate(m, cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * grow + 1,) * 2))
        bg = crop[m == 0]
        if bg.size:
            crop = crop.copy()
            crop[m == 0] = np.median(bg.reshape(-1, 3), axis=0)
    return cv2.cvtColor(crop, cv2.COLOR_BGR2RGB)


def _inside_any(d, others) -> bool:
    cx, cy = d.center
    return any(cv2.pointPolygonTest(o.contour.reshape(-1, 1, 2)
                                    .astype(np.int32),
                                    (float(cx), float(cy)), False) >= 0
               for o in others)


def relabel(dets: list, bgr: np.ndarray, params, classifier,
            model: Optional[ClipModel] = None) -> list:
    """Give each detection CLIP's label where CLIP is sure.

    dets: Detections from the classical classifier, including its 'other'
    blobs (they are only kept if CLIP rescues them). params: the
    ClassifierParams. classifier: the FastenerClassifier (used to measure a
    screw's head from its edges). Returns the detections to report; parts
    still 'other' are dropped unless show_other is set.
    """
    from .classifier import HEX_HEAD_TOP, HEX_SCREW, OTHER, TARGET_CLASSES

    p = params
    if model is None:
        model = get_model(p.clip_model, p.clip_device, p.clip_head)
    if model is None or not dets:
        return [d for d in dets if d.label != OTHER or p.show_other]

    known = [d for d in dets if d.label != OTHER]
    todo = list(known)
    if p.clip_rescue_other:
        # 'other' blobs inside a part already found are pieces of it
        todo += [d for d in dets if d.label == OTHER and
                 not _inside_any(d, known)]
    if not todo:
        return [d for d in dets if p.show_other]

    crops = [crop_part(bgr, d.contour, p.clip_crop_pad,
                       p.clip_mask_neighbours) for d in todo]
    probs = model.probs(crops)
    labels = model.labels

    out = []
    for d, pr in zip(todo, probs):
        i = int(np.argmax(pr))
        best, conf = labels[i], float(pr[i])
        old = d.label
        d.info['clip_label'] = best
        d.info['clip_conf'] = round(conf, 3)
        d.info['classical_label'] = old

        if old == OTHER:
            if best in TARGET_CLASSES and conf >= p.clip_rescue_min_conf:
                _set_label(d, best, conf, old, classifier)
                out.append(d)
            elif p.show_other:
                out.append(d)
            continue

        if conf < p.clip_min_conf:
            out.append(d)                      # not sure: classical stands
            continue
        if best == OTHER:
            if p.clip_drop_non_fasteners:
                continue
            out.append(d)
            continue
        if best == old or (old == HEX_HEAD_TOP and best == HEX_SCREW):
            # agree (a hex head seen from the top stays as it was: from
            # above, nobody can tell a screw's head from a bolt's)
            if best == old:
                d.score = max(float(d.score), conf)
            out.append(d)
            continue
        _set_label(d, best, conf, old, classifier)
        out.append(d)

    if p.show_other:
        out += [d for d in dets if d.label == OTHER and d not in todo]
    return out


def _set_label(d, label, conf, old, classifier):
    """Relabel one detection. A new screw gets its rotated box and head
    from its edges (same code as the classical screws); a part that is no
    longer a screw loses them."""
    from .classifier import HEX_SCREW
    d.label = label
    d.score = conf
    d.info['reason'] = f'CLIP {conf:.0%} {label} (shape rules: {old})'
    if label == HEX_SCREW:
        if d.rotated_box is None:
            d.rotated_box = cv2.boxPoints(
                cv2.minAreaRect(d.contour)).astype(np.int32)
        if 'head' not in d.info:
            try:
                head = classifier._screw_head(d.contour)
            except Exception:                            # noqa: BLE001
                head = None
            if head is not None:
                d.info['head'] = head
    else:
        d.rotated_box = None
        d.info.pop('head', None)
