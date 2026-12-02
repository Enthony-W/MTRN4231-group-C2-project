#!/usr/bin/env python3
"""Train CLIP's type classifier (the "head") from labelled part pictures.

Tony's CLIP labeller (fastener_detector/clip_labeller.py) compares each
part's picture with written descriptions. That can't tell this tray's hex
nuts from its washers (they look alike in words), so this trains a small
classifier on CLIP's picture fingerprints of real, checked examples. The
detector then uses it to decide WHICH type a part is; the written
descriptions still decide whether it is a fastener at all ("other").

Input: a folder of crops made the way the detector makes them
(clip/<id>.png = exactly what CLIP is given, from clip_labeller.crop_part)
and a labels file, a JSON list of {"id", "scene", "label"} with label
hex_screw / hex_bolt / washer (anything else, e.g. "skip", is left out).

    python3 tools/train_clip_head.py CROP_DIR LABELS.json config/clip_fastener_head.npz

It first tests itself: 5 rounds, each holding out a fifth of the tray
layouts ("scene") and training on the rest, and prints how many held-out
parts it gets right next to the written descriptions alone. Then it trains
on everything and writes the .npz that classifier.clip_head points at.

Needs torch + transformers (as clip_labeller.py).
"""
import argparse
import datetime
import json
import os
import sys

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from fastener_detector.clip_labeller import ClipModel  # noqa: E402

TYPES = ['hex_screw', 'hex_bolt', 'washer']
SCALE = 30.0           # logit scale the classifier is trained with


def variants(rgb):
    """The 8 turns and flips of a picture: a part looks the same however it
    lies, so each example is learned in all 8."""
    out = []
    for im in (rgb, rgb[:, ::-1]):
        for k in range(4):
            out.append(np.ascontiguousarray(np.rot90(im, k)))
    return out


def train(torch, X, Y, weight_decay=1e-3, epochs=300):
    """Logistic regression on the (unit length) fingerprints."""
    W = torch.zeros(len(TYPES), X.shape[1], requires_grad=True)
    b = torch.zeros(len(TYPES), requires_grad=True)
    opt = torch.optim.Adam([W, b], lr=0.05)
    Yt = torch.tensor(Y)
    for _ in range(epochs):
        opt.zero_grad()
        loss = torch.nn.functional.cross_entropy(SCALE * X @ W.T + b, Yt) + \
            weight_decay * (W ** 2).sum()
        loss.backward()
        opt.step()
    return W.detach(), b.detach()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('crop_dir')
    ap.add_argument('labels')
    ap.add_argument('out')
    ap.add_argument('--model', default='openai/clip-vit-base-patch32',
                    help='the CLIP model the detector uses (classifier.clip_model)')
    args = ap.parse_args()

    import torch
    data = [x for x in json.load(open(args.labels)) if x['label'] in TYPES]
    y = np.array([TYPES.index(x['label']) for x in data])
    scene = np.array([x['scene'] for x in data])
    model = ClipModel(args.model)

    def embed(images):
        out = []
        for k in range(0, len(images), 64):
            inp = model.proc(images=images[k:k + 64], return_tensors='pt')
            inp = {a: v.to(model.device) for a, v in inp.items()}
            with torch.no_grad():
                e = model._features(model.model.get_image_features(**inp))
            out.append((e / e.norm(dim=-1, keepdim=True)).float().cpu())
        return torch.cat(out)

    crops = [cv2.cvtColor(cv2.imread(os.path.join(args.crop_dir, 'clip', x['id'] + '.png')),
                          cv2.COLOR_BGR2RGB) for x in data]
    emb = embed(crops)
    aug = embed([v for c in crops for v in variants(c)]).view(len(crops), 8, -1)

    # Held-out test: whole layouts left out of training
    text_p = (model.scale * emb @ model.text.float().cpu().T).softmax(-1)
    text_pred = [model.labels[i] for i in text_p.argmax(-1).tolist()]
    pred = np.zeros(len(y), int)
    for f in range(5):
        tr, te = scene % 5 != f, scene % 5 == f
        W, b = train(torch, aug[tr].reshape(-1, aug.shape[-1]), np.repeat(y[tr], 8))
        pred[te] = (SCALE * emb[te] @ W.T + b).argmax(-1).numpy()
    print(f'{len(y)} parts from {len(set(scene.tolist()))} layouts: ' +
          ', '.join(f'{TYPES[c]} {int(np.sum(y == c))}' for c in range(len(TYPES))))
    print(f'held-out layouts, written descriptions only: '
          f'{sum(p == TYPES[t] for p, t in zip(text_pred, y))}/{len(y)} right')
    print(f'held-out layouts, trained classifier:        {int(np.sum(pred == y))}/{len(y)} right')
    for i in np.where(pred != y)[0]:
        print(f'  wrong: {data[i]["id"]} is a {TYPES[y[i]]}, said {TYPES[pred[i]]}')

    W, b = train(torch, aug.reshape(-1, aug.shape[-1]), np.repeat(y, 8))
    np.savez(args.out, W=W.numpy().astype(np.float32), b=b.numpy().astype(np.float32),
             labels=np.array(TYPES), scale=np.float32(SCALE), clip_model=np.array(args.model),
             examples=np.array([int(np.sum(y == c)) for c in range(len(TYPES))]),
             trained=np.array(datetime.date.today().isoformat()))
    print(f'wrote {args.out}')


if __name__ == '__main__':
    main()
