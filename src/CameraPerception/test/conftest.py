"""The existing classifier tests check the classical rules on synthetic
drawings, so CLIP is switched off for them; test_clip_labeller.py tests the
CLIP step with a stand-in model."""
import os

os.environ.setdefault('FASTENER_DISABLE_CLIP', '1')
