# Pose test stills

Still photos of one upright person each, used by `tests/unit/test_pose.cpp` to measure how well
the pose module finds the arm keypoints. Every image is public domain or CC0 according to its
Wikimedia Commons file page (checked 2026-11-30); the statement on that page is quoted below.
Images were downloaded as Commons thumbnails and, where larger, scaled down so the longer side
is 640 px (re-encoded as JPEG); nothing else was changed.

| File | Arms | Source page | Licence on the source page | Author / credit given there |
|------|------|-------------|-----------------------------|-----------------------------|
| `officer_arms_down.jpg` | down | [2d TSB hosts promotion ceremony for JA (8344470).jpg](https://commons.wikimedia.org/wiki/File:2d_TSB_hosts_promotion_ceremony_for_JA_(8344470).jpg) | Public domain (PD-USGov-Military-Army: work of the U.S. Army) | U.S. Army photo by Candy C Knight |
| `red_dress_arms_down.jpg` | one down, one hand on hip | [Lynda Carter at The Heart Truth 2009.jpg](https://commons.wikimedia.org/wiki/File:Lynda_Carter_at_The_Heart_Truth_2009.jpg) | Public domain (PD-USGov-HHS: work of the U.S. Department of Health and Human Services) | The Heart Truth |
| `runner_arms_raised.jpg` | both raised | ['Deep Steel' soldier recounts Boston Marathon experience 130415-A-AU369-524.jpg](https://commons.wikimedia.org/wiki/File:%27Deep_Steel%27_soldier_recounts_Boston_Marathon_experience_130415-A-AU369-524.jpg) | Public domain (PD-USGov-Military-Army) | Spc. Nathan Goodall |
| `boxer_arms_raised.jpg` | both raised and out | [Carlos Coello campeón WMC.jpg](https://commons.wikimedia.org/wiki/File:Carlos_Coello_campe%C3%B3n_WMC.jpg) | CC0 1.0 (Creative Commons Zero, Public Domain Dedication) | Hualaanmt, "own work" |
| `sprinter_arms_out.jpg` | both out sideways | [Tinus Osendarp.jpg](https://commons.wikimedia.org/wiki/File:Tinus_Osendarp.jpg) | Public domain (PD-anon-70-EU: anonymous work, 1936) | Unknown photographer, Nationaal Archief (Spaarnestad Photo) |
| `footballer_hands_on_hips.jpg` | hands on hips | [Paolo Ferrario - 1970 - AC Cesena.jpg](https://commons.wikimedia.org/wiki/File:Paolo_Ferrario_-_1970_-_AC_Cesena.jpg) | Public domain (PD-Italy, and PD-1996 for the United States) | Unknown author |
| `yoga_hands_at_chest.jpg` | elbows out, hands together at the chest | [Woman yoga pose.jpg](https://commons.wikimedia.org/wiki/File:Woman_yoga_pose.jpg) | CC0 1.0 (Creative Commons Zero, Public Domain Dedication) | BodyBendYoga / Nappy.co |

Notes on the licences: the PD-anon-70-EU tag on `sprinter_arms_out.jpg` covers the European
Union; the page states no United States status. The CC0 dedications are the uploaders'
statements. Several images show named people; they are used only as test data.

## Annotations: `truth.jsonl`

One line per image: the person box `[x, y, width, height]` and the six arm keypoints in COCO
numbering (5 left shoulder, 6 right shoulder, 7 left elbow, 8 right elbow, 9 left wrist,
10 right wrist; left and right are the person's own), as `[x, y]` pixels of the stored file.

**The points and boxes were placed by hand, by looking at the images on a pixel grid, and are
approximate** (a few pixels; shoulders under clothing and wrists under gloves or cuffs are the
least certain). They are good enough for PCK at 0.1 to 0.2 of the box size, not for finer
measures. The boxes run from the outermost visible part of the person to the image edge where
the body is cut off.
