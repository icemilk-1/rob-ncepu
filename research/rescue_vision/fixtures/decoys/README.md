# Football distractor photographs

`images/basketball.jpg` is [Basketball.jpeg](https://commons.wikimedia.org/wiki/File:Basketball.jpeg)
by Reisio, released into the public domain by the author. The original file is
unmodified. Its empty YOLO label file records that the frame contains no soccer
ball. Inspect the false positive count and image count for this negative-only
fixture. Precision, recall and F1 are undefined when both target and prediction
counts are zero.

`images/synthetic_stone.png` and `images/synthetic_pipe.png` are procedural
OpenCV drawings with a seeded noise background, faceted rock polygons and a
round culvert opening respectively. Their labels also contain zero soccer
balls. The three-frame test detected zero soccer positives with either checkpoint.
These stylized fixtures only check the inference workflow on simple distractors.

`images/stone.jpg` is the unmodified [Pebble.jpg](https://commons.wikimedia.org/wiki/File:Pebble.jpg)
by deavmi under [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/).
It is labeled as a negative image.

The [Pipe used for culvert](https://commons.wikimedia.org/wiki/File:Pipe_used_for_culvert_-_geograph.org.uk_-_6071095.jpg)
photo returned HTTP 429 and is absent from the evaluation.
