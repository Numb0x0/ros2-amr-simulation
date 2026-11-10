#!/usr/bin/env python3
"""Backward-compatible entry point: the red-only detector is now the colour detector
(colour_object_detector.py) with its default target colour, red."""
from amr_demo.colour_object_detector import main

if __name__ == '__main__':
    main()
