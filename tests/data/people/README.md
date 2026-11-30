# Annotated stills with people

Used by `tests/unit/test_person_detector.cpp` to measure the person detector (recall and
precision at IoU 0.5).

## Annotations

`truth.jsonl` has one line per image: `{"image": "<file>", "people": [[x, y, w, h], ...]}`,
in pixels of the file as stored here, `x, y` the top-left corner. Every person visible in the
image is listed.

The boxes were drawn by hand by looking at each image (zoomed, with a pixel grid) and are
approximate: expect a few pixels of error on each edge. A box covers the visible body,
including hats and hands, not carried objects. Where the frame cuts a person off, the box
stops at the frame edge. Boxes were drawn before the detector was run on the images.

## Images

All are from Wikimedia Commons. Each file page states the CC0 1.0 Universal Public Domain
Dedication (checked 2026-11-30, through the Commons API licence field for every file and by
reading the file page for `hiker.jpg` and `lucerne_field.jpg`). They were downloaded as the
1280-pixel-wide renderings Commons serves; `hiker.jpg` and `stepping_stones.jpg` were then
re-encoded as JPEG (ffmpeg, `-q:v 4`) to stay under 300 KB. Nothing else was changed.

| File | People | Source | Author (as given) | Licence |
|------|--------|--------|-------------------|---------|
| `bike.jpg` | 1, near, full body | https://commons.wikimedia.org/wiki/File:Man_standing_with_bike_(Unsplash).jpg | Rodion Kutsaev (frostroomhead) | CC0 1.0 |
| `fog_field.jpg` | 1, near, cut off at the bottom, from behind | https://commons.wikimedia.org/wiki/File:Man_in_a_foggy_green_field_(Unsplash).jpg | Jordan McQueen (jordanfmcqueen) | CC0 1.0 |
| `hiker.jpg` | 1, middle distance, from behind | https://commons.wikimedia.org/wiki/File:Mountaineering_Man_Trail_Path_Mountains.jpg | Hermann (via Pixabay) | CC0 1.0 |
| `lucerne_field.jpg` | 1, far, black and white, legs hidden by the crop | https://commons.wikimedia.org/wiki/File:Man_Standing_in_a_Field_of_Lucerne(GN04741).jpg | State Government Photographer (History Trust of South Australia), circa 1915 | CC0 1.0 |
| `mountain_top.jpg` | 1, near, dark against the sky, cut off at the bottom | https://commons.wikimedia.org/wiki/File:Man_on_top_of_mountain_(Unsplash).jpg | Dan Gold (danielcgold) | CC0 1.0 |
| `shore.jpg` | 2, middle distance, overlapping | https://commons.wikimedia.org/wiki/File:2_women_walking_on_shore.jpg | Tirachard Kumtanom | CC0 1.0 |
| `stepping_stones.jpg` | 4, far to middle distance, black and white | https://commons.wikimedia.org/wiki/File:Young_girls_walking_on_stepping_stones,_Burton_Street,_Clare(GN10582).jpg | State Government Photographer | CC0 1.0 |

## Limits

Eleven people in seven stills, mostly upright and well lit, none seen from above. The test
catches a broken detector; it is not a measure of how well the detector works from a drone.
