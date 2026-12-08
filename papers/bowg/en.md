> **TL;DR** BoWG is a loop closure detector for places that all look alike, such as the inside of a pipe or a corridor of identical offices. It keeps the fast bag-of-words recipe of DBoW2, but also scores which visual words sit close together in the image, smooths the score with the previous frame, and can compare how features are spread around the image. On New College it finds 94.23% of true loops with zero false alarms (DBoW2: 60.53%), and it runs at 16 ms per image on a CPU over 17,565 images.

| At a glance | |
|---|---|
| **Task** | Visual loop closure detection: decide whether the current camera frame shows a place the robot has already visited |
| **Input → output** | A new keyframe and a database of past keyframes → the matching past frame (or none), checked with a fundamental matrix |
| **Core idea** | Add "word groups" (a visual word together with the words crowded inside its keypoint circle) to the usual bag-of-words score, blend in the previous frame's score, and optionally compare the angular spread of features |
| **Tested on** | New College, City Centre, Bicocca25b (public), and a figure-eight loop of 6-inch PVC pipe built by the authors |
| **Headline result** | Recall at 100% precision of 94.23 / 91.04 / 72.39% vs 60.53 / 59.63 / 60.07% for DBoW2, at 8–19 ms per image on a CPU (DBoW2: 6–13 ms) |
| **Code** | Released: github.com/EdgarFx/BoWG |

## Why this paper

Every SLAM system drifts. A car that drives three laps around an underground garage will, after the third lap, believe it is a few meters and a few degrees away from where it really is. **Loop closure** fixes this: the system recognizes "I have been here before", adds a constraint between the current pose and the old one, and the optimizer pulls the whole trajectory back into shape.

The catch is that recognition must be nearly perfect. One false loop closure (saying "this is pillar B3" when it is really pillar D3) ties two different places together and can fold the whole map. As the paper puts it, "incorrect detection and relocalization pose a greater risk than accumulative drift".

Garages, tunnels, pipes and office corridors are where recognition is hardest, because every place looks like every other place (**perceptual aliasing**). DBoW2, the bag-of-words library inside ORB-SLAM and VINS-Mono, is fast but confuses such places. Learned descriptors do better but want a GPU.

BoWG is a CPU-only upgrade of the DBoW2 recipe for exactly these scenes. The code is released and keeps DBoW2's data structures, and each of its three additions (spatial neighborhoods, temporal smoothing, feature layout) is a small trick that garage SLAM could borrow.

## Before you read

- **Loop closure detection.** Compare the current camera frame with all earlier keyframes and decide which one, if any, shows the same place. Because a false match is so costly, detectors are tuned for extremely high precision, even if some true loops are missed.
- **Keypoints, descriptors and keypoint size.** A detector such as ORB finds distinctive points and computes for each a **descriptor**, a short code for the patch around it (ORB and BRIEF use 256-bit binary codes). Multi-scale detectors also give each keypoint a **size** s that grows with the image scale it was found at. In Figure 3 below each word is drawn as a circle of radius s.
- **Bag of words (BoW).** Matching every descriptor against thousands of old images is too slow. BoW clusters training descriptors into a fixed tree-shaped **vocabulary** of "visual words", and an image becomes a histogram of its words. Words are weighted by **TF-IDF**: more if frequent in this image (term frequency), less if common across the database (inverse document frequency). An **inverse index** lists, for each word, the images containing it, so a query only touches images sharing a word. A **direct index** stores each image's features by tree node, to speed up feature matching later.
- **Vector quantization, the root of the trouble.** Snapping a descriptor to one of a million words throws information away. Different patches land on the same word, and in a repetitive scene the same few words appear everywhere, so histograms of different places look alike.
- **Precision, recall and "recall at 100% precision".** Precision is the share of reported loops that are real. Recall is the share of real loops that were reported. Because one false loop can wreck a map, the standard score in this field is the highest recall a method reaches while still making zero false detections.
- **Geometric verification.** After appearance says "frame 120 looks like frame 4,512", the two images' features are matched and RANSAC fits a **fundamental matrix**, the 3×3 matrix relating corresponding points in two views of one rigid scene. If enough matches agree with it, the frames really show the same 3D structure.

## The problem

Loop closure methods trade discrimination against speed. The paper places itself against these families.

| Approach | How it works | Where it fails |
|---|---|---|
| Bag of words (DBoW2) | TF-IDF histogram of visual words, inverse index, temporal and geometric checks afterwards | Quantization: in pipes and corridors, many different places produce the same word histogram |
| Direct feature matching | Skip the words and match raw descriptors | Better precision and recall, but too slow for large maps |
| FAB-MAP | Probabilistic model with a Chow–Liu tree that learns which words tend to appear together | Ignores where words sit in the image; the tree is built offline and is expensive |
| Bag of Word Pairs (BoWP) | Indexes pairs of nearby words | Needs expensive SURF features, uses raw features as words, and requires both words of a pair to match exactly, which leaves few matches |
| Learned descriptors (FILD++, BoSP-Topo, ESA-VLAD) | A neural network makes a global image descriptor | Strong results, but run on a GPU |

Temporal information is also underused: most BoW systems use "the previous frames matched nearby too" only as a final yes/no check. So the gap is something as fast as DBoW2, on a CPU, that sees more than a word histogram.

## Key idea

Keep the bag-of-words machinery, and add three cheap sources of evidence to the similarity score.

1. **Word groups.** For each visual word in an image, count how many other words lie inside its keypoint circle. A word with neighbors becomes a "word group" whose weight is that count. Two images now match strongly only if they share words **and** those words are crowded in a similar way.
2. **Temporal score.** If the previous frame matched old frame j − 1, the current frame probably matches old frame j. So blend the current score with the previous one, with a weight that shrinks when the two disagree.
3. **Feature distribution.** Cut the image into pie slices around a center and count features per slice. In a pipe, two places with the same texture often have their features bunched in different directions. Comparing the slice counts, allowing for any rotation of the slices, gives a third score.

The best candidate then still goes through the usual temporal and geometric checks.

![Figure 1 (top half). Left: the four ingredients of the BoWG similarity score: words, word groups, feature distribution and the temporal score. Right: F1 score against speed in frames per second; blue methods are learned and ran on a GPU, black ones on a CPU. BoWG (red star) has the highest F1, about 0.97, at about 67 FPS; only DBoW2 is faster, at a much lower F1 (read off the plot). (From the paper.)](fig1.jpg)

**An analogy.** You are dropped on a street in a new town and asked whether you have been there before. Every street has a bakery, a pharmacy and a café, so a list of shops (bag of words) is useless. Remembering that here the bakery sits in a crowded row of shops, while on the other street it stands alone, is better (word groups). If the last street you recognized was 5th Avenue, 6th Avenue is a good guess now (temporal score). And all the shops being on the left side of this street is one more clue (feature distribution).

| | DBoW2-style BoW | BoWG |
|---|---|---|
| What is compared | Which words appear, TF-IDF weighted | Words + word groups (+ angular feature layout) |
| Spatial information | None until geometric verification | Neighborhood counts inside every score |
| Temporal information | Only as a final check over k frames | Inside the score (blended with the previous score) and as a final check |
| Data structures | Vocabulary tree, inverse and direct index | The same, plus online word-group tables and an optional distribution table |

## How it works

```flow
1. Extract features | ORB-style multi-scale keypoints with binary descriptors; each keypoint keeps its size.
2. Quantize into words | An offline vocabulary tree (10 branches, 6 levels, 1 million words) maps each descriptor to a word.
3. Build word groups | Each word plus every word inside its keypoint circle; weight = members − 1, TF-IDF refined online.
4. Score the candidates | Normalized word score + word group score (+ distribution score), blended with the previous frame's score.
5. Group into islands | Past frames above a threshold that are close in time are summed; the best island wins.
6. Verify | Temporal consistency with the last k matches, then a RANSAC fundamental matrix using the direct index.
```

![Figure 2. The full BoWG pipeline. Yellow: features. Orange: words from the offline vocabulary. Green: online word groups. Blue: the optional distribution analysis (pie slices on a pipe image). Pink: scoring and verification. Dotted lines: the database update. (From the paper.)](fig2.jpg)

In Figure 2 the new image enters top left, three branches (words, word groups, distribution) compute their scores, and everything meets in the pink scoring box. Only frames that survive the verification boxes on the right are reported, and every processed frame is added to the database.

### Step 1: Extract features

For each new keyframe the authors detect multi-scale features following ORB (other detectors also work; the pipe test uses Good Features to Track, GFTT). Descriptors are binary (the paper cites BRIEF), so comparing two of them is one XOR and a bit count. What matters for BoWG is that each keypoint keeps its **position** and its **size**: size defines a word group in Step 3.

### Step 2: Quantize descriptors into words

The vocabulary tree is built offline as in DBoW2: descriptors are clustered with k-medians (k-means++ seeding) into kw = 10 groups, each group again into 10, for Lw = 6 levels, giving 10⁶ = one million words. It is trained on 20,000 images of the Bovisa 2008-09-01 dataset (indoor and outdoor, separate from all test data). A descriptor finds its word with 10 comparisons per level, 60 in total instead of a million.

**Word score.** Each image becomes a TF-IDF vector over words, and the raw word score sw(It, Itj) between the query It and an old image Itj is the similarity of these vectors, as in DBoW2. The raw value depends on the scene (a feature-rich frame scores higher against everything), so it is normalized:

```
ηw(It, Itj) = sw(It, Itj) / sw(It, It−1)
```

The denominator, the score against the frame just before the query, is the best score the query can realistically expect (a normalization taken from Cadena et al.). Example: if the query scores 0.050 against the previous frame and 0.034 against an old frame, ηw = 0.68. The same normalization is applied to every score below, so each lives on a similar scale near [0, 1].

### Step 3: Build word groups

This is the core contribution. The definition, in the paper's words: "for a word i with size s in image t, all other words whose distance from word i is smaller than s and the word i form a word group", and the group's ID is simply i. The weight of the group is the number of words in it minus one, written w(i)g,t. In other words, **the weight is the number of neighbors inside word i's circle**. A word with no neighbor forms no group.

![Figure 3. Four cases of word groups. A word's circle is its keypoint size; a neighbor counts when its center (dot) lies inside the circle. First: two centers inside word i's red circle, weight 2. Second: one center inside, weight 1. Third: words i and j each contain two centers, so both form groups of weight 2. Fourth: no center lies inside any circle, so there is no word group. (From the paper.)](fig3.jpg)

The relation is asymmetric: a large keypoint (found at a coarse scale) can collect many neighbors, a small one usually collects none.

**What a word group does and does not record.** As the equations are written, the group is identified only by its center word i, and the neighbors enter only through the count. So two images both "contain word group 12" if both contain word 12 with at least one neighbor inside its circle, whatever those neighbors are. This is deliberately looser than Bag of Word Pairs, which requires both words of a pair to match and, the authors argue, finds too few matches. Our reading of why it still helps: in a repetitive pipe the same words appear everywhere, but how crowded each word's surroundings are varies from place to place, and isolated words, often unstable detections, drop out of the group vector entirely.

**Refined weight (TF-IDF for groups).** Raw counts are reweighted like words are:

```
w̃(i)g,t = [ w(i)g,t / Σi w(i)g,t ] · log( Σt Σi w(i)g,t / Σt w(i)g,t )
```

- The first factor is the **term frequency**: the share of image t's total group weight that belongs to group i.
- The second is the **inverse document frequency**: the total group weight in the whole database divided by the total weight group i has collected over all images, inside a log. A group that is heavy in every image (a texture repeated everywhere) gets a small factor. A rare group gets a large one.

Toy numbers for illustration, not from the paper. Image t has two groups: group 12 with weight 2 and group 90 with weight 1, so the TF factors are 2/3 and 1/3. Suppose the database holds a total group weight of 50,000, of which group 12 has collected 17 and group 90 has collected 2,000. Then the IDF factors are ln(50,000/17) ≈ 7.99 and ln(25) ≈ 3.22, and the refined weights are 5.33 and 1.07. The rare group 12 dominates the image's group vector.

**Online, not trained.** The word vocabulary is fixed offline, but word groups depend on the scene, so their statistics are learned while the robot drives. Figure 4 shows how they hang under the vocabulary tree.

![Figure 4. The BoWG database. Yellow tree: the offline vocabulary; leaves (level 0) are words, the root is level Lw. Green circles under some words: word groups, created online, with their inverse index and cumulative-weight table. Orange: the direct index. Blue: the distribution table. (From the paper.)](fig4.jpg)

The database in Figure 4 has six parts:

| Part | What it stores | Why |
|---|---|---|
| Vocabulary tree | Offline word clusters | Descriptor → word |
| Word-group table | For each group ID i, the cumulative weight Σt w(i)g,t over all images | Gives the IDF denominator in one lookup |
| Word inverse index | For each word, the images that contain it and its weight there | A query only visits images sharing a word |
| Word-group inverse index | For each group, the images that contain it and its refined weight | The same, for groups |
| Direct index | For each image, its features sorted by tree node at one chosen level | Fast feature matching in Step 6 |
| Distribution table | One distribution vector per image (optional) | Fast distribution score |

**Word group score.** Two images are compared with

```
sg(I1, I2) = 1                                   if Σi w̃(i)g,1 · w̃(i)g,2 > 1
           = 1 − √( 1 − Σi w̃(i)g,1 · w̃(i)g,2 )   otherwise
```

The sum is a dot product of the two images' group vectors over the groups they share. For two vectors of length one, ‖a − b‖² = 2 − 2·(a·b), so 1 − √(1 − a·b) = 1 − ‖a − b‖/√2: the score is a distance turned into a similarity, the same form as DBoW2's L2 score. The clamp at 1 catches rounding. Our reading is that the group vectors are scaled to unit length before this step, as in DBoW2; otherwise refined weights like 5.33 above would push every dot product past 1. The paper does not say.

The mapping is strongly convex. A dot product of 0.25 gives a score of 0.13, 0.5 gives 0.29, 0.9 gives 0.68 and 0.99 gives 0.90. Only images whose group vectors really point the same way get a high score.

The group score is normalized like the word score, ηg(It, Itj) = sg(It, Itj) / sg(It, It−1), and the two are blended:

```
ηsim = λ1 · ηw + (1 − λ1) · ηg
```

λ1 sets how much to trust words versus groups. The paper does not report its value.

### Step 4: Score the candidates (temporal score and distribution score)

**Temporal score.** The observation: if the previous query It−1 formed a loop with old frame Itj−1, the current query It very likely forms a loop with Itj, the frame right after it. Following the Markov assumption of earlier probabilistic loop-closure work, only the immediately previous score is used. The weight of that previous score is adaptive:

```
wprev = wmax / [ 1 + ( (η(It, Itj) − η(It−1, Itj−1)) / α )² ]
ηtemp = wprev · η(It−1, Itj−1) + (1 − wprev) · η(It, Itj)
```

- wmax is the largest weight the previous score can get.
- α sets how large a score difference counts as "large".
- When the current and previous scores agree, wprev is close to wmax and the two are averaged. When they differ by much more than α, wprev falls toward zero and the current score stands alone.

The paper says this adaptive form is there "to reduce transient errors". Our reading: a single odd score in the previous frame (a blurred image, a momentary false match) does not drag the current one along, while scores that agree from frame to frame reinforce each other.

Toy numbers for illustration, not from the paper. Take wmax = 0.5 and α = 0.3.

- Current score 0.74, previous 0.70: the difference 0.04 gives wprev = 0.5 / (1 + 0.018) ≈ 0.49, and ηtemp = 0.49 × 0.70 + 0.51 × 0.74 ≈ 0.72. Almost unchanged: consistent evidence is kept.
- Current score 0.495, previous 0.20: the difference 0.295 gives wprev = 0.5 / (1 + 0.97) ≈ 0.25, and ηtemp ≈ 0.25 × 0.20 + 0.75 × 0.495 ≈ 0.42. A match that was not supported one frame earlier loses some of its score.

Two details are left open. The paper does not say whether the previous score is raw or already blended (the latter would make it a running filter). And the island score in Step 5 is written with ηsim, not ηtemp, although Figure 7 runs "with" and "without temp"; our reading is that ηtemp replaces ηsim when the temporal score is on.

**Feature distribution score (optional).** The authors noticed that in pipes, images from different places with similar features often have those features bunched in different parts of the image. So they describe the layout itself.

![Figure 5. The distribution analysis. The image is cut into m fan-shaped slices ("batches") around a center O; batch k starts at angle φk. Counting features per slice gives the distribution vector vd, one count per slice. Rolling the vector one slot at a time and stacking the results gives the distribution matrix (top right), whose diagonal stripes show the same pattern shifted. (From the paper.)](fig5.jpg)

The image is split into m pie slices around a center point O; slice k starts at angle φk = (2π/m)·k. The paper does not say how O is chosen; in the pipe images of Figure 2 the rays meet at the middle of the round view. Counting the features in each slice gives

```
v = [n0, n1, …, nm−1]
```

which is then scaled to unit length, written v̂.

A pipe robot rolls a lot. Rolling the camera rotates the image, which shifts features from one slice to the next: a cyclic shift of v. To compare layouts regardless of roll, the query's vector is written out in all m shifts as the columns of an m × m distribution matrix, M = [mij] with mij = v̂((i + j) mod m). The distribution score is then taken over the m columns:

```
sd(It, Itj) = max over i of ‖ Mi − v̂tj ‖₂        (as printed)
```

As printed this takes the **largest** distance, which is the worst alignment. Comparing the best alignment (the smallest distance, equivalently the largest dot product for unit vectors) is what makes the score roll-invariant, and Figure 10(d) shows the true place getting the highest distribution score. Our reading is that the intended score is the best alignment, turned into a similarity when it is normalized to ηd. The paper gives no formula for that normalization.

Toy numbers for illustration, not from the paper. Take m = 4. The query has 3 features in slice 0, 1 in slice 1 and none elsewhere: v̂ ≈ [0.95, 0.32, 0, 0]. An old image of the same place, taken with the robot rolled by one slice, has v̂ ≈ [0, 0.95, 0.32, 0]. One of the four shifts of the query matches it exactly (distance 0). An old image with features spread evenly, v̂ = [0.5, 0.5, 0.5, 0.5], is at distance 0.86 from every shift. The layout separates them even if their words were identical.

With the distribution score switched on, the final similarity becomes

```
ηsim = λ1 · ηw + λ2 · ηg + (1 − λ1 − λ2) · ηd
```

The authors present this module as useful in confined spaces or with high frame rates, and switch it off for all three public datasets.

### Step 5: Group the candidates into islands

Any old frame whose score against the query exceeds a threshold (the paper also calls it α, a second use of the symbol) is a candidate. But if old frame 120 matches, frames 119 and 121 usually match too, and they would compete with each other. Following DBoW2, frames close in time are merged into an **island** VTi covering timestamps tni … tmi, and the island is scored as a whole:

```
H(It, VTi) = Σ over j from ni to mi of ηsim(It, Itj)
```

The island with the highest total wins. Summing rewards a place that matches over several consecutive frames, which a single lucky look-alike frame rarely does.

### Step 6: Verify (temporal, then geometric)

**Temporal verification.** As in DBoW2, the winning island must agree with the islands chosen for the previous k queries: the matches for It−Δt, …, It−kΔt must fall on intervals that nearly overlap with this one. If they do, only the single best frame It′ inside the island is kept.

**Geometric verification.** The query and It′ are matched feature by feature and RANSAC fits a fundamental matrix; the loop is accepted only if it fits. The slow part is finding correspondences. With the **direct index**, a query feature is only compared with features of the old image that sit under the same vocabulary-tree node at a chosen level. In Figure 4 the leaves are level 0 and the root is level Lw = 6, so a higher level means fewer, coarser nodes, more features per node, more comparisons and fewer missed matches. Table III in the results shows this trade-off: level 5 reaches the same recall as the main result at a fraction of the cost of exhaustive matching.

## Worked example

**Part 1. A query in a garage.** Toy numbers for illustration, not from the paper. A car is driving its second lap of a garage. The query frame shows pillar B3. The database holds the true place P (frame 120, from lap one) and a look-alike Q (frame 455, pillar D3, same paint, same lamps). Take λ1 = 0.5, wmax = 0.5, α = 0.3 for the temporal weight, and a candidate threshold of 0.4.

| Stage | True place P | Look-alike Q | What happened |
|---|---|---|---|
| Raw word score (query vs previous frame: 0.050) | 0.034 | 0.037 | Q shares slightly more words |
| Normalized word score ηw | 0.68 | 0.74 | Plain BoW would pick Q |
| Raw group score (query vs previous frame: 0.040) | 0.032 | 0.010 | Around P the same words are crowded the same way |
| Normalized group score ηg | 0.80 | 0.25 | |
| ηsim = 0.5·ηw + 0.5·ηg | 0.74 | 0.495 | P now leads |
| Previous query's score vs P−1 / Q−1 | 0.70 | 0.20 | P was already matching one frame ago |
| wprev | 0.49 | 0.25 | |
| ηtemp | 0.72 | 0.42 | Q loses support |
| Island score (neighbors above 0.4) | 0.66 + 0.72 + 0.61 = 1.99 | 0.42 | P has three consecutive matching frames, Q one |

The island around P wins. The previous two queries matched islands around frames 118–120, so temporal verification (k = 2) passes, RANSAC finds a fundamental matrix with frame 120, and the loop is reported. Plain BoW would have picked Q, leaving only the geometric check between that error and the map.

**Part 2. The real pipe test.** To test severe aliasing, the authors built a figure-eight loop of 6-inch PVC pipe and marked four areas A–D (Figure 9).

![Figure 9. (a)–(d) Example camera images from areas A–D inside the pipe; they are nearly indistinguishable. (e) The 6-inch PVC test loop, with the four areas marked. (From the paper.)](fig9.jpg)

Look at panels (a)–(d) in Figure 9: dark center, bright wall, a green tool tip at the bottom. No human would tell them apart. The test takes one new query frame from area A, the true loop area, and scores it against 40 reference frames, 10 from each area. GFTT features are used.

![Figure 10. Similarity of one area-A query against 40 reference frames (blue: area A, red: B, orange: C, green: D; dashed lines are area averages). (a) Plain BoW gives area C a higher average than the true area A. (b) BoWG gives area A clearly the highest scores. (c) The word-group score alone. (d) The distribution score alone. (From the paper.)](fig10.jpg)

Reading the bars of Figure 10 (approximate values read off the plot):

| Score | Area A (true) | Best wrong area | What it means |
|---|---|---|---|
| (a) Plain BoW, area average | about 0.081 | about 0.087 (area C) | BoW prefers the wrong area; some single frames of B and D also beat A |
| (b) BoWG, area average | about 0.021 | about 0.011 (area C) | The true area now averages about twice the best wrong one |
| (c) Word-group score only | about 0.018 | about 0.006 (area C) | The largest share of the separation; the best single A frame (about 0.037) towers over all others |
| (d) Distribution score only | about 0.009 | about 0.003 (area B) | Area C, which shares many features with A, scores low here |

The authors draw two points from this. The word-group score separates the true area so clearly that the best A frame is far above anything else, which makes it easy to choose a threshold. And area C, which shares many features with A (that is why plain BoW liked it), has those features arranged differently, so the distribution score rejects it. That is exactly the motivation of Step 4.

## Results

**Setup.** Three public datasets: New College (1,073 images; repeated archways, uniform walls and bushes), City Centre (1,237 images; urban roads, dynamic objects), and Bicocca25b (1,757 images kept from 52,695 to reach about 1 Hz; indoor office corridors and libraries). Only the left camera image is used. The distribution module is off. Baselines: traditional BoWP, FAB-MAP, RTAB-Map and DBoW2, and learned FILD++ (deep features and proximity graphs), BoSP-Topo (bag of SuperPoints with graph verification) and ESA-VLAD (second-order attention with NetVLAD). The metric is recall at 100% precision. Numbers for BoWP, FILD++, BoSP-Topo and ESA-VLAD are copied from their papers; the rest were run by the authors.

**Recall (%) at 100% precision (Table I)**

| Method | New College | City Centre | Bicocca25b |
|---|---|---|---|
| BoWP † | 59.78 | 66.80 | – |
| FAB-MAP ⋆ | 46.73 | 34.02 | 25.75 |
| RTAB-Map | 82.99 | 75.04 | 65.67 |
| DBoW2 | 60.53 | 59.63 | 60.07 |
| FILD++ † (GPU) | 82.37 | 90.01 | – |
| BoSP-Topo † (GPU) | 91.00 | **92.00** | – |
| ESA-VLAD (GPU) | 91.02 | 90.31 | – |
| **BoWG** | **94.23** | 91.04 | **72.39** |

⋆ FAB-MAP never reaches 100% precision; its rows are at 98.47%, 97.85% and 90.79% precision. † BoWP, FILD++ and BoSP-Topo used both left and right images on New College and City Centre; BoWG used only the left one.

**Average time per image in seconds (Table II)**

| Method | New College | City Centre | Bicocca25b |
|---|---|---|---|
| BoWP | 0.4410 | 0.3930 | – |
| FAB-MAP | 0.1985 | 0.2566 | 0.4066 |
| RTAB-Map | 0.3384 | 0.3514 | 0.0748 |
| DBoW2 | **0.0113** | **0.0125** | **0.0063** |
| FILD++ (GPU) | – | 0.0321 | – |
| BoSP-Topo (GPU) | 0.1157 | 0.1122 | – |
| ESA-VLAD (GPU) | 0.0506 | 0.0501 | – |
| **BoWG** | 0.0151 | 0.0186 | 0.0083 |

BoWG ran on an Intel Core i9 at 2.2 GHz; BoWP's times are from its paper, the rest were measured by the authors.

**Scalability.** On the full 10 Hz Bicocca25b sequence (17,565 images), BoWG takes 16 ms per query on average and 37 ms at most.

![Figure 6. BoWG time per image over the 17,565-image Bicocca25b sequence. Blue: total. Red: word-group processing, the largest part and the one that grows with the database. Green: words. Orange: features. Purple: verification. (From the paper.)](fig6.jpg)

In Figure 6 the total climbs from about 7–8 ms to about 20 ms, with spikes near 35 ms at the end (read off the plot). Almost all the growth is word-group processing, as the group inverse index lengthens.

**Ablation: word groups and temporal score (no post-verification).**

![Figure 7. Precision–recall curves with temporal and geometric checks switched off. Dotted: plain BoW. Dashed: BoWG without the temporal score. Solid: BoWG with it. Blue: New College, red: City Centre, green: Bicocca25b. (From the paper.)](fig7.jpg)

In Figure 7 each step lifts the curve on all three datasets. On New College (blue), plain BoW has fallen below 0.6 precision by about 0.6 recall, BoWG without the temporal score is at about 0.7 there, and BoWG with it keeps about 0.93 precision up to about 0.8 recall (read off the plot).

**Ablation: number of temporally consistent matches k (no geometric check).**

![Figure 8. Precision–recall on Bicocca25b without geometric verification, for k = 0, 2, 4, 6 previous matches that must agree. More required agreement raises precision and costs some recall. (From the paper.)](fig8.jpg)

In Figure 8, with k = 0 precision drops to about 0.46 at the far end of the curve, around 0.76 recall. With k = 2 the curve ends near 0.83 precision at about 0.73 recall, with k = 4 near 0.95 at about 0.67, and with k = 6 near 0.97 at about 0.61 (all read off the plot). The paper does not state which k the main results use.

**Geometric verification: how to find correspondences (Table III, New College)**

| Technique | Recall % | Time ms/image: median / mean / std | Max ms |
|---|---|---|---|
| Direct index, level 3 | 79.09 | 0.216 / 0.935 / 1.058 | 2.516 |
| Direct index, level 4 | 92.79 | 0.235 / 0.683 / 0.922 | 2.489 |
| Direct index, level 5 | 94.23 | 0.854 / 0.664 / 0.615 | 3.944 |
| Exhaustive matching | 94.71 | 7.093 / 4.649 / 3.577 | 10.909 |

All four keep 100% precision.

How to read these numbers:

- **Against other CPU methods, the gain is large.** On New College BoWG recovers 94.23% of loops with no false alarm, against 60.53% for DBoW2 and 82.99% for RTAB-Map. On the office corridors of Bicocca25b, to our eyes the scene closest to a garage, it is 72.39% against 60.07% and 65.67%.
- **Against learned methods, it is level, not dominant.** BoWG beats ESA-VLAD (91.02%) and BoSP-Topo (91.00%) on New College by about 3 points, but BoSP-Topo is higher on City Centre (92.00% vs 91.04%). The learned methods' numbers come from their own papers, two of them use stereo pairs, and none reports Bicocca25b, so the comparison is indicative.
- **The cost over DBoW2 is about 1.3–1.5×.** 15.1 vs 11.3 ms on New College, 18.6 vs 12.5 ms on City Centre, 8.3 vs 6.3 ms on Bicocca25b. Every other method is several times slower than both.
- **"25 times faster"** compares BoWG's 16 ms on 17,565 images with FAB-MAP's 407 ms on 1,757 images (Table II): a ratio of 25.4 on a ten times larger database.
- **Recall at 100% precision is set by the single worst false positive**, so gaps of one or two points between strong methods are fragile; gaps of 30 points are not.
- **The direct index is a free lunch at level 5.** Same recall as the headline (94.23%), median 0.85 ms instead of 7.1 ms for exhaustive matching. Level 3 loses 15 points of recall because too few true correspondences are found.

## Limitations

What the authors say:

- BoWG has more hyperparameters than plain BoW, and they may need tuning for very different environments, although the authors report gains over BoW even with non-optimal settings.
- The feature distribution analysis only helps in some scenes (confined spaces, high frame rates) and is switched off on the public datasets.

What we notice:

- **No hyperparameter values.** λ1, λ2, wmax, α (both of them), the number of slices m, the candidate threshold, the island time gap and the k used for the main tables are not given. The released code is the only place to find them.
- **The hard case is tested qualitatively.** The pipe experiment, the paper's motivating scenario, is one query against 40 reference frames, shown as bar charts. There is no precision–recall curve, no full trajectory and no comparison with learned methods in the pipe.
- **The distribution module has no quantitative result at all.** It is only shown in Figure 10(d).
- **Equation inconsistencies** (see Steps 4–5): the distribution score printed as a maximum distance, α used for two things, and the island score written with ηsim rather than ηtemp. A reimplementer must guess.
- **The word group discards neighbor identities**, so two arrangements with the same neighbor counts look identical. The limits of this choice are not studied.
- **Mixed baselines.** Learned-method results are copied from papers with different settings (stereo vs mono), and newer learned place recognition models are not compared.
- **Same viewing direction only.** Like any BoW method on a forward camera, BoWG will not match a place driven through in the opposite direction; the paper does not discuss this. The F1 vs speed plot of Figure 1 also does not name its dataset.

## Questions you might have

**Q. Why not simply use a learned descriptor like NetVLAD?**
Learned global descriptors are strong (ESA-VLAD reaches 91.02% on New College), but in this paper they run on a GPU, and their training data may look nothing like the inside of a pipe or a garage. BoWG stays close to DBoW2's CPU cost (8–19 ms per image against 6–13 ms) and its vocabulary does not need to see the target scene, because word groups are built online. If you already run a GPU and your scenes are well covered by training data, a learned descriptor may be the easier choice; the newest learned baseline in the paper is from 2022.

**Q. Does a word group really encode "which words appear together"?**
Only partly. As written in the paper, a word group is identified by its center word, and its weight is how many other words lie inside the center's keypoint circle. The identities of those neighbors are not used in the score. So it encodes "word 12, and it sits in a crowded spot", not "word 12 next to word 7". The authors chose this on purpose: Bag of Word Pairs, which matches exact pairs, finds too few matches.

**Q. DBoW2 already checks temporal consistency. What does the temporal score add?**
DBoW2's check is a final yes/no filter on the chosen island. BoWG additionally blends each candidate's score with the score its predecessor got one frame earlier, before candidates are ranked. A true revisit, which matches frame after frame, keeps its score; a look-alike that only matches now loses some of it. In Figure 7, with post-verification off, this blending lifts the precision–recall curves more than word groups do (our reading of the plot).

**Q. Where does the extra cost over DBoW2 come from, and will it grow?**
From word-group processing (Figure 6): it is the largest part of the time and grows with the database, from a few ms to about 15–20 ms over 17,565 images. Building one image's groups is a cheap radius search among its keypoints; querying walks the group inverse index, whose lists grow with the map. For a garage-sized map (thousands of keyframes) the paper's numbers suggest tens of milliseconds at most; a city-scale map would need testing.

**Q. What would I need to run this myself?**
The released code, an ORB-style feature extractor, a vocabulary (theirs: 20,000 Bovisa images, 10 branches, 6 levels) and a keyframe stream. λ1, wmax, α, the threshold and k must be tuned on your data, since the paper does not report them. On a ground vehicle the distribution module's roll invariance is not needed as designed (see the practical lens for another use).

## Practical lens

**Where it fits a parking stack.** BoWG replaces the DBoW2 loop-closure block of a visual SLAM system and keeps its interfaces. Repetitive pillars, identical parking lines and uniform lighting in an underground garage are exactly the aliasing it targets, and it is the cheapest upgrade to try before learned place recognition. It complements AVM SLAM with weighted GICP against AVM distortion (Sensors 2023): that work handles local accuracy, while a robust loop detector keeps a multi-lap garage map from drifting or folding.

**What would break on a real car.**

- **Fundamental matrix on AVM images.** AVM images are a synthetic top-down view of the ground plane. Matching two such views is a 2D rigid transform or a homography, not a fundamental matrix, which is ill-conditioned for a planar scene. The verification step needs to change.
- **Parked cars change.** The cars in the slots differ on every visit, and many of BoWG's word groups will sit on them. The paper does not test a scene whose content changes like this between visits.
- **Opposite-direction revisits.** A car often drives a garage aisle in both directions. A front camera then sees completely different images, and BoWG, like DBoW2, will not match them.
- **Tuning.** With no reported hyperparameters, a labeled garage sequence is needed to tune λ1, wmax, α and k before trusting any result.

**What you could try in a week.** Record two or three laps of an underground garage with the front camera and a reference trajectory from LiDAR SLAM. Label true loops by distance (for example within 3 m and 30° of heading). Run DBoW2 and the released BoWG code on the same frames and compare recall at 100% precision and time per frame on the onboard computer. Then repeat with the distribution module on, using the car center of the AVM image as the slice center O.

**Paper opportunity.** On a top-down AVM image, a yaw rotation of the car turns the image around the car center, which is a cyclic shift of BoWG's pie-slice histogram (exact for whole slices; our observation, not the paper's). So the distribution score, built for pipe roll, becomes a yaw-invariant layout descriptor for garages, which would also match an aisle driven in the opposite direction. Combining it with word groups on AVM features and a 2D rigid-transform check instead of the fundamental matrix would be a "robust AVM loop closure in repetitive garages" study that builds directly on weighted-GICP AVM SLAM.

## Key terms

- **Perceptual aliasing**: different places that produce nearly the same sensor data, so appearance alone confuses them.
- **Visual word**: a cluster of similar feature descriptors; images are described by which words they contain.
- **TF-IDF**: a weight that grows with how often a word (or group) appears in this image and shrinks with how common it is across the database.
- **Word group**: in BoWG, a visual word together with all words whose keypoints lie inside its keypoint circle; its weight is the number of such neighbors.
- **Inverse index / direct index**: per word, the images that contain it / per image, its features sorted by vocabulary-tree node.
- **Island**: a run of consecutive old frames that all match the query, scored as one candidate.
- **Recall at 100% precision**: the share of true loops found while making no false detection at all.
- **Fundamental matrix**: the 3×3 matrix linking matching points in two views of the same rigid 3D scene; used to verify a loop geometrically.
