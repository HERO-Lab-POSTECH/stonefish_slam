#!/usr/bin/env python3
"""Train the camera loop source's ORB vocabulary (core/camera_place_recognition.py) on recordings.

usage: train_camera_vocabulary.py OUT.npz BAG [BAG ...] [--every 2.0] [--words 1024]

One document per ``--every`` seconds of left images (about the keyframe spacing), ORB descriptors of
the histogram-equalised image as the node computes them, k-majority words on a sample, idf over the
documents. Train on recordings other than the ones the loop closure is judged on.
"""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from camera_bag import scan  # noqa: E402

from stonefish_slam.core.camera_place_recognition import image_descriptors, train_vocabulary  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out')
    ap.add_argument('bags', nargs='+')
    ap.add_argument('--every', type=float, default=2.0)
    ap.add_argument('--words', type=int, default=1024)
    ap.add_argument('--image-topic', default='/bluerov2/stereo/left/image_color')
    a = ap.parse_args()
    cv2.setNumThreads(1)
    orb = cv2.ORB_create(nfeatures=2000)
    docs = []
    for bag in a.bags:
        # first image of every --every-second window
        _, _, imgs = scan(bag, a.image_topic, lambda t: (int(t // a.every), t % a.every))
        for k in sorted(imgs):
            docs.append(image_descriptors(imgs[k][1], orb))
        print(bag, 'documents', len(imgs), flush=True)
    voc = train_vocabulary(docs, k=a.words)
    voc.save(a.out)
    print('documents', len(docs), 'words', a.words, 'words in every document', int(np.sum(voc.idf == 0)),
          'idf median', round(float(np.median(voc.idf)), 3), '->', a.out)


if __name__ == '__main__':
    main()
