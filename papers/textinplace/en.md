> **TL;DR** In a multi-floor building, the corridor on floor 2 can look exactly like the corridor on floor 5, and appearance-only place recognition picks the wrong one. TextInPlace first retrieves candidates by appearance, then reads the text in the images (room numbers, floor signs) and moves the candidates whose text matches the query to the top. On the authors' new five-floor dataset it reaches Recall@1 85.4%, against 67.5% for the best appearance-only baseline (BoQ).

| At a glance | |
|---|---|
| **Task** | Visual place recognition indoors, where different places look the same |
| **Input → output** | One query image + a database of reference images → a ranked list of database images (the top one is "where I am") |
| **Core idea** | Retrieve the top-K by a global descriptor, then re-rank them by how much of the query's discriminative text (strings with digits, or strings an LLM picks) also appears in each candidate |
| **Tested on** | Maze-with-Text (new: 5 floors, 1,305 queries, 8,540 database images) and three TextLCD sequences |
| **Headline result** | Recall@1 85.4% vs 67.5% for BoQ with all five floors in one database; +5.7 points on TextLCD seq2, no gain on seq1 and seq4 |
| **Code** | Dataset, code and trained models: github.com/HqiTao/TextInPlace |

## Why this paper

Think of a multi-level parking garage. Level B2 and level B3 have the same pillars, the same painted lines, the same lighting. A camera-based place recognizer that says "I have been here before" will happily match B2 to B3, and one such false loop closure can fold two floors of the map onto each other.

A human does not have this problem. We look for "B2" on the wall or "C-17" on the pillar. This paper builds that habit into a visual place recognition (VPR) pipeline. The experiments are in a university teaching building, not a garage, but the failure it attacks (repetitive man-made structure) is exactly the one garages pose.

What you get from it: a simple, reproducible recipe for adding text verification behind any retrieval model, a small dataset that isolates the "identical floors" problem, and honest ablation numbers that show how much of the gain comes from text and how much from fine-tuning.

## Before you read

- **Visual place recognition (VPR) is image retrieval.** Every reference image in a database is turned into one vector, the **global descriptor**. The query image is turned into a vector the same way, and the database images whose vectors are nearest are returned. The position attached to the top result is the answer.
- **Recall@K.** The share of queries for which at least one of the top K returned images lies within a set distance of the query's true position. Recall@1 asks "was the first answer right?"; Recall@5 asks "was a right answer somewhere in the first five?".
- **Perceptual aliasing.** Two different places that produce nearly the same image. No descriptor, however good, can separate two images that are the same. Repetitive buildings create this on purpose.
- **Backbone and aggregation.** A VPR network has two parts. The backbone (here ResNet-50) turns the image into a grid of local features. The aggregation layer squeezes that grid into the single global descriptor. BoQ (Bag-of-Queries) is an aggregation layer that uses attention.
- **Attention in one line.** A "query" vector scores every item in a list, the scores are turned into weights that sum to 1, and the output is the weighted average of the items. It is a learned way to say "look mostly at these parts".
- **Scene text spotting (STS).** Reading text in natural images. It has two stages: **detection** (where are the text boxes?) and **recognition** (which characters are inside each box?).

## The problem

The paper argues that indoor VPR is weak mainly because man-made buildings are repetitive and symmetric, and it lists what existing methods do about it.

| Approach | How it works | Where it fails |
|---|---|---|
| One-stage VPR (NetVLAD, CosPlace, MixVPR, BoQ, SALAD) | Nearest neighbour search on one global descriptor | Two floors with the same design give nearly the same descriptor. A bigger backbone such as DINOv2 does not help, because the images really are alike. |
| Two-stage VPR (Patch-NetVLAD, TransVPR, R2Former, SelaVPR) | Retrieve the top 100, then re-rank by matching local features | Repeated structure gives many consistent but false correspondences, so the wrong floor passes the check too. |
| Text-based localization (TextPlace, TextSLAM, TextLCD) | Read scene text and use it for localization or loop closure | The text spotter is a separate off-the-shelf module and becomes the computational bottleneck. Key text is selected with a hand-made dictionary. Most rely on odometry or other spatial-temporal constraints to build a text map. |

Figure 1 shows the failure. The query Q-1 is a corridor on floor 2. The database holds four near-identical corridors from different floors. Local feature matching between Q-1 and the wrong image DB-4 produces a dense bundle of matches (panel b), so the robot concludes "same place". The only real difference is a small sign: "F2" in one image, "F5" in the other (panel c).

![Figure 1. (a) One query (Q-1) and four look-alike database images from different floors; only DB-1 (green) is the same place. (b) Local feature matching draws many green match lines between Q-1 and the wrong image DB-4, so a robot says "same place". (c) The floor signs read "F2" and "F5", which is how a human tells them apart. (From the paper.)](fig1.jpg)

The paper also criticizes the existing text datasets. In TextLCD, the closest public dataset, the data come from only three floors, and much of the text was filmed close up and from the front to make reading easy. A robot driving down a corridor sees signs small, far away and at an angle.

## Key idea

Use appearance to get close, and use text to decide.

1. **Appearance first.** A global descriptor retrieves the top-K candidates. This step is cheap and already narrows 8,540 images to a handful that look right.
2. **Read the signs.** A text spotter reads the text in the query and in the candidates.
3. **Keep only text that identifies a place.** "Emergency Exit" is on every floor. "506" is on one door. A filter keeps the second kind.
4. **Re-rank.** Candidates that share the query's discriminative text move to the top.

To keep the cost down, the two networks (retrieval and text spotting) share the first part of the backbone.

**An analogy.** You come out of a hotel lift and every corridor looks the same. You do not study the carpet pattern more carefully. You look for your room number. The carpet tells you that you are in the right hotel; the number tells you that you are at the right door.

| | Appearance-only VPR | TextInPlace |
|---|---|---|
| Evidence used | How the scene looks | How the scene looks, then what the signs say |
| Second stage | None, or local feature matching | Text match score on the top-K |
| Identical floors | Confused | Separated if a floor or room sign is readable |
| No text in view | Works as usual | Falls back to the appearance ranking (our reading; see Step 6) |
| Extra cost | None | About 161 ms per query for text spotting |

## How it works

```flow
1. Split the backbone | A frozen front part M1 is shared; the back part M2 is used once for retrieval and once for text spotting.
2. Build the global descriptor | BoQ attention blocks with learned queries turn the feature map into one 16,384-d vector.
3. Retrieve the top-K | Nearest neighbours of the query descriptor in the database, by Euclidean distance.
4. Spot scene text | A detector finds text boxes and a recognizer reads them, in the query and in the retrieved images.
5. Filter discriminative text | Keep strings that contain a digit (rule), or ask GPT-4o-mini which strings identify a place (LLM).
6. Re-rank by text score | Score each candidate by the share of the query's discriminative strings it also contains.
7. Train the VPR branch | Only the retrieval branch is trained: outdoor data first, then indoor fine-tuning.
```

Steps 1–6 happen at run time. Step 7 is training.

![Figure 2, left half. (a) The local parameter sharing network: the image goes through the shared front M1, then splits into M_STS (top, snowflake: frozen, feeds text spotting) and M_VPR (bottom, flame: trained, feeds attention-based aggregation with the learned queries Q). The descriptors D1…Dn of a training batch feed the multi-similarity loss. (b) One BoQ block: the learned queries Q pass through self-attention, then act as the query in a cross-attention over the feature map F_VPR, giving the block output O_i. (From the paper.)](fig2.jpg)

### Step 1: Split the backbone

A pre-trained model M turns the image into a feature map of size C × H × W (channels, height, width). The paper cuts M in two: a front part M1 and a back part M2.

- **M1 is frozen and shared.** It is computed once per image, and both branches use its output.
- **M2 is used by both branches**, as M_VPR in the retrieval branch and as M_STS in the text branch.

In Figure 2 the text branch carries a snowflake (frozen) and the retrieval branch a flame (trained), and the paper says only the VPR branch is trained. So, as we read it, the two copies of M2 start from the same structure but end with different weights, and the part that is truly shared at run time is M1. That is why the paper calls the sharing "local". The paper does not say at which layer the cut is made.

Why do it at all? Earlier text-based methods run a complete text spotter next to a complete VPR network, and the paper names that as the bottleneck. Sharing the early layers removes part of the duplicated work. Step 4 and the Results section show how much this saves in practice.

### Step 2: Build the global descriptor

The retrieval branch follows BoQ. Its building block is multi-head attention (MHA), which the paper writes as:

```
MHA(q, k, v) = softmax( q · kᵀ / √d ) · v
```

`q` is the query, `k` the keys, `v` the values, and `d` the feature dimension. The dot product `q · kᵀ` scores how well the query matches each key, the softmax turns the scores into weights that sum to 1, and the output is the weighted sum of the values. Dividing by √d keeps the scores in a range where the softmax does not saturate.

A two-line example. Toy numbers for illustration, not from the paper. One query looks at three image locations and the scaled scores are 2.0, 0.0 and −1.0.

- Softmax weights: e² ≈ 7.39, e⁰ = 1, e⁻¹ ≈ 0.37, sum 8.76, so the weights are 0.84, 0.11 and 0.04.
- The output is 84% the first location's feature. The query has "picked" that part of the image.

BoQ applies this in two moves per block. Each block i owns a fixed set of **learned queries** Q. These are trainable vectors that do not depend on the input image. Think of each as a standing question such as "is there a door frame pattern like this?".

```
Qⁱ = MHA(Q, Q, Q) + Q                 (self-attention among the queries)
Oⁱ = MHA(Qⁱ, Fⁱ_VPR, Fⁱ_VPR)          (cross-attention: queries read the feature map)
O  = Concat(O¹, O², …)                (stack the outputs of all blocks)
```

- **First line.** The queries attend to each other, and the result is added back to Q. This lets the queries share context, so they do not all ask the same thing.
- **Second line.** The updated queries Qⁱ act as the query, and the feature map Fⁱ_VPR acts as both key and value. Each query pulls out a weighted average of the image locations that answer its question. Fⁱ_VPR is the previous block's feature map F^(i−1)_VPR passed through one more transformer encoder layer, so later blocks see more processed features.
- **Third line.** The outputs of all blocks are concatenated, and a linear layer reduces the size. That vector is the global descriptor.

The fully connected layer of the original backbone is removed, and this aggregator is attached in its place. The descriptor has 16,384 dimensions (Table II of the paper), the same as the ResNet-50 BoQ baseline. The paper does not state the number of blocks or queries.

### Step 3: Retrieve the top-K

Descriptors of all database images are computed in advance. For a query, a K-nearest-neighbour search by Euclidean distance returns the top-K database images. This takes 2.9 ms per query on the full five-floor database.

The paper does not state the value of K used by TextInPlace. It does say that all two-stage baselines re-rank the top 100. Because re-ranking raises Recall@5 as well as Recall@1 in the ablation, K must be larger than 5.

### Step 4: Spot scene text

The text branch uses a detector M_det (DPText-DETR) and a recognizer M_rec (DiG) that were trained separately, joined by the "bridge" and "adapter" of an earlier text spotting paper (the baseline calls this combination DG-Bridge Spotter). None of this is trained here.

![Figure 2, right half. (c) The scene text spotting branch. Bottom: the detection head finds text boxes on the feature map F_STS. Top: the same boxes are cropped from the image ("3", "FLOOR") and passed through the recognizer's feature extractor. The bridge merges the recognizer's features with the features cropped from F_STS, and the recognition head outputs the strings on the right. (From the paper.)](fig3.jpg)

Follow Figure 2 (c) from the bottom up.

```
P_det  = M_det(F_STS)                         (detect)
F_crop = Crop(F_STS, P_det)                   (cut the boxes out of the feature map)
I_crop = Crop(I, P_det)                       (cut the same boxes out of the image)
F_rec  = M_rec(I_crop)                        (recognizer features)
F      = F_rec + Linear(MHA(Conv(F_crop)))    (bridge)
```

- **Detect.** The detector takes the feature map F_STS and predicts text boxes P_det.
- **Crop twice.** Each box is cut out of the original image I and also out of the detector's feature map.
- **Recognize.** The image crop goes through the recognizer's own backbone and gives F_rec.
- **Bridge.** The cropped detector features pass through a convolution, an attention layer and a linear layer, and are added to F_rec. In words: the recognizer reads the pixels, and the bridge hands it what the detector already "knew" about that region.

Why the bridge? In a plain two-step pipeline the recognizer only sees the cropped pixels, so any error in the box is passed on and the detector's knowledge is thrown away. The bridge keeps the two modules separate (either can be swapped) while reducing that loss. The adapter, two linear layers with an activation between detector and recognizer, aligns the features of the two stages.

The output is a list of strings per image, such as "3" and "FLOOR".

### Step 5: Filter discriminative text

Not all text helps. "Fire Hydrant" and "Emergency Exit" appear on every floor, so matching them would add confusion. The paper offers two filters.

- **Rule-based filter (the default, "TextInPlace").** Keep a string only if it contains a digit. The reasoning: indoors, places are told apart by numbers, such as door numbers.
- **LLM-based filter ("TextInPlace-L").** Send the recognized strings to GPT-4o-mini with the prompt in Figure 3 and let it return the distinctive ones.

![Figure 3. The prompt for the LLM-based filter. The green box explains the task and gives one solved example: from "4F 401 Hydrant FUNE Fire K 12345 12561112 1 4" the distinctive texts are "4F, 401, 4". The blue box is a new query, and the red box is the model's answer: "501, 5F". (From the paper.)](fig4.jpg)

The prompt in Figure 3 shows what the LLM adds. It is told that "12345" is not distinctive although it is a number (the rule would keep it), and that numbers implying a floor must agree with the floor. In the example the recognizer has also produced junk such as "FUNE" and "MANHALKUN"; both filters drop these, the rule because they have no digit.

### Step 6: Re-rank by text score

For each of the top-K candidates, compute:

```
Score_sim(T_query, T_db) = |T_query ∩ T_db| / |T_query|
```

T_query is the set of discriminative strings in the query image and T_db the set in one database image. The numerator counts the strings that appear in both, and the denominator is the number of strings in the query. The score is between 0 and 1, and candidates are re-ranked by it, higher first.

Two examples.

- Query {"506"}. Candidate A has {"504", "5F"}: nothing in common, score 0/1 = 0. Candidate B has {"506"}: score 1/1 = 1. B moves above A.
- Query {"4F", "401", "4"}. A candidate with {"4F", "402"} shares one of three strings, score 1/3 ≈ 0.33. A candidate with {"4F", "401"} scores 2/3 ≈ 0.67.

Three properties of this score are worth noticing. The first is from the formula; the other two are our reading, because the paper does not spell them out.

- **It is a set match on whole strings.** "506" and "5O6" (a misread zero) do not match. There is no fuzzy matching in the formula.
- **Ties.** Many candidates will share the same score (often 0). The sensible behaviour is to keep the appearance order among equal scores, so that text only overrides appearance when it has something to say.
- **No text in the query.** The denominator is then 0. The natural handling is to skip re-ranking and keep the appearance ranking.

Why re-rank instead of filtering the whole database by text? The paper's answer is in its comparison with TextLCD: text alone throws away appearance. A sign "3F" is seen from many positions on floor 3, so text decides the floor or the door, and appearance decides the rest.

### Step 7: Train the VPR branch

Only the retrieval branch (M_VPR and the aggregator) is trained, in two phases.

**Phase 1, outdoor.** Train on GSV-Cities, a large urban dataset with 524k images of 62k places.

**Phase 2, indoor fine-tuning.** Indoor VPR training sets are scarce, so the paper converts a visual localization dataset (Naver Labs, which has a 6-DOF camera pose for every image) into VPR classes, following CosPlace. An image f belongs to class (e_i, n_j, h_k) when:

```
⌊x / M⌋ = e_i ,   ⌊y / M⌋ = n_j ,   ⌊heading / α⌋ = h_k
```

x and y are the image's position, and ⌊·⌋ rounds down. The floor is cut into squares of side M, and each square is cut again by viewing direction in steps of α. Images in the same square that look the same way form one "place". The paper sets M = 2 and α = 3 and gives no units for either.

A quick example. Toy numbers for illustration, not from the paper. With M = 2, an image taken at x = 7.3, y = 12.9 falls in cell (⌊3.65⌋, ⌊6.45⌋) = (3, 6). An image at x = 7.9, y = 13.4 is in the same cell. If both look the same way they are positives for each other; an image in cell (4, 6) is a different class.

**The loss** is the multi-similarity loss. For image i with descriptor D_i, let P_i be its positives (same class), N_i its negatives, and s_ij the cosine similarity between D_i and D_j:

```
L_MS = (1/N) Σ_i {  (1/α) · log[ 1 + Σ_{j∈P_i} exp( −α (s_ij − λ) ) ]
                  + (1/β) · log[ 1 + Σ_{j∈N_i} exp(  β (s_ij − λ) ) ]  }
```

λ is a similarity threshold, and α and β set how hard positives and negatives are pushed. (This α is not the heading step above; the paper reuses the letter.) The first line is large when a positive is *less* similar than λ. The second line is large when a negative is *more* similar than λ. So the loss pulls same-place images above the threshold and pushes different-place images below it, and it spends most of its effort on the pairs that violate it most. The paper does not give the values of α, β and λ.

A numeric feel. Toy numbers for illustration, not from the paper: take λ = 0.5, α = 2, β = 50.

- A positive with s = 0.9 contributes exp(−2 × 0.4) ≈ 0.45; a positive with s = 0.3 contributes exp(0.4) ≈ 1.49. The poorly matched positive counts about three times more.
- A negative with s = 0.3 contributes exp(−10) ≈ 0.00005; a negative with s = 0.7 contributes exp(10) ≈ 22,000. A look-alike negative dominates everything.

**Settings.** AdamW, learning rate 1 × 10⁻⁴ for outdoor training and 5 × 10⁻⁵ for fine-tuning. A batch holds 64 places with 4 images each (256 images). Training runs for 10 epochs with early stopping, on images resized to 320 × 320, on two NVIDIA RTX 3090 GPUs. Testing uses one GPU and 640 × 480 images.

### The dataset: Maze-with-Text

The second contribution is the benchmark. It was recorded in a university teaching building.

- **Recording.** A handheld Insta360 One X3 panoramic camera, 3840 × 1920 video, on five floors. On each floor two videos follow about the same route at different times: one becomes the queries, the other the database.
- **Poses.** OpenVSLAM turns each video into keyframes and a trajectory. The turning points of the two trajectories are matched by hand to put them in one coordinate frame. Loop closure is switched on by hand only where the route clearly crosses itself, to avoid false loop closures (the very problem the paper studies).
- **Images.** Each panoramic keyframe is cut into four perspective images of 640 × 480 with a 90° field of view. A text detector then keeps, as queries, only the images that contain scene text.

![Figure 4. The trajectories on the five floors, drawn in 3D. Red is the query run, blue the database run, and the green dot is the starting point. The two runs on each floor follow almost the same route. (From the paper.)](fig5.jpg)

| | Floor 1 | Floor 2 | Floor 3 | Floor 4 | Floor 5 | All |
|---|---|---|---|---|---|---|
| Queries | 280 | 253 | 258 | 245 | 269 | 1,305 |
| Database | 1,368 | 2,268 | 1,588 | 1,720 | 1,596 | 8,540 |

Unlike TextLCD, the text here is seen at whatever distance and angle the walk happened to give, and most images also show the corridor structure around the sign.

## Worked example

**Part 1. A real case from the paper.** Figure 5 shows three hard queries from Maze-with-Text, one per column. Take the right column.

![Figure 5, left half (Maze-with-Text). Top row: three query images with their discriminative text ("113", "3", "506"). Middle row: the top-1 result without re-ranking, all wrong (red border): "114", "2", and "504", "5F". Bottom row: the top-1 result with text re-ranking, all correct (green border), with the same text as the query. (From the paper.)](fig6.jpg)

| Stage | What happens |
|---|---|
| Query | A long corridor with yellow walls. The spotter reads a door plate; after filtering, T_query = {"506"}. |
| Retrieval | The global descriptor ranks first a corridor that looks the same. |
| Text of that candidate | {"504", "5F"}. Going by the labels, it is another door on the same floor (our reading). |
| Score | Shared strings: none. Score = 0/1 = 0. |
| Another candidate in the top-K | Text {"506"}. Score = 1/1 = 1. |
| After re-ranking | The "506" image is top-1. Correct. |

The other two columns show the two other kinds of confusion. In the middle column the query is a stairwell marked "3" and the appearance winner is the same stairwell one floor down, marked "2": the cross-floor case. In the left column "113" is confused with its neighbour "114": the next-door case.

**Part 2. The same logic in a garage.** Toy numbers for illustration, not from the paper. The car is on level B2 next to pillar C17. The database covers B1 to B3.

| Rank by appearance | Level and pillar | Text read | Kept by the digit rule | Score |
|---|---|---|---|---|
| 1 | B3, pillar C17 | "B3", "C17", "EXIT" | "B3", "C17" | 1/2 |
| 2 | B2, pillar C18 | "B2", "C18" | "B2", "C18" | 1/2 |
| 3 | B2, pillar C17 | "B2", "C17", "EXIT" | "B2", "C17" | 2/2 |

The query text is {"B2", "C17"}. "EXIT" has no digit and is dropped. Rank 3 is the only candidate that matches both strings, so it moves to the top. Notice that either string alone would not be enough: "C17" exists on every level and "B2" is all over level B2. The score needs both, and it needs appearance to have put the right image in the top-K in the first place.

## Results

**Setup.** Recall@1 and Recall@5 on two datasets. On Maze-with-Text each floor is tested alone (queries and database from that floor), and then "All" puts the five floors in one database. "All" is not an average of the floors: it is the hard case where other floors can be retrieved. The baselines are ten one-stage and four two-stage VPR methods, all with the weights released by their authors. Methods on a DINOv2 backbone are tested at 224 × 224 and MixVPR at 320 × 320 because of input-size limits; the rest at 640 × 480. The paper does not state the distance threshold that defines a correct match.

**Maze-with-Text, all five floors in one database** (Table II of the paper)

| Method | Backbone, descriptor size | Recall@1 / Recall@5 |
|---|---|---|
| NetVLAD | VGG-16, 32768 | 58.2 / 76.7 |
| SFRS | VGG-16, 4096 | 59.5 / 77.5 |
| CosPlace | ResNet-50, 2048 | 50.0 / 65.6 |
| EigenPlaces | ResNet-50, 2048 | 60.9 / 77.5 |
| ConvAP | ResNet-50, 4096 | 62.8 / 78.9 |
| MixVPR | ResNet-50, 4096 | 62.4 / 79.3 |
| BoQ | ResNet-50, 16384 | 67.5 / 84.1 |
| DINOv2-BoQ | DINOv2-B, 12288 | 65.7 / 80.8 |
| SALAD | DINOv2-B, 8448 | 61.6 / 75.6 |
| CricaVPR | DINOv2-B, 4096 | 57.7 / 75.9 |
| Patch-NV (2-stage) | VGG-16, 2826×4096 | 65.0 / 77.5 |
| TransVPR (2-stage) | ViT, 1200×256 | 62.9 / 78.4 |
| R2Former (2-stage) | ViT, 500×131 | 61.1 / 75.6 |
| SelaVPR (2-stage) | DINOv2-L, 61×61×128 | 56.7 / 71.9 |
| **TextInPlace** | ResNet-50, 16384 | **85.4 / 93.9** |
| **TextInPlace-L** | ResNet-50, 16384 | **86.1 / 95.5** |

**The two hardest floors, each tested alone** (Recall@1 / Recall@5)

| Method | Floor 3 | Floor 5 |
|---|---|---|
| NetVLAD | 64.7 / 84.5 | 63.6 / 86.6 |
| SFRS | 71.7 / 91.5 | 56.5 / 80.7 |
| CosPlace | 53.5 / 74.0 | 37.6 / 52.8 |
| EigenPlaces | 71.7 / 91.9 | 56.1 / 81.0 |
| ConvAP | 63.6 / 82.6 | 48.0 / 68.4 |
| MixVPR | 64.3 / 83.3 | 45.0 / 63.6 |
| BoQ | 77.1 / 92.3 | 66.2 / 89.2 |
| DINOv2-BoQ | 74.0 / 89.5 | 59.5 / 79.6 |
| SALAD | 67.8 / 86.8 | 47.6 / 68.8 |
| CricaVPR | 66.3 / 84.5 | 47.6 / 68.4 |
| Patch-NV | 76.4 / 90.3 | 62.8 / 83.3 |
| TransVPR | 77.1 / 91.5 | 69.1 / 90.7 |
| R2Former | 64.3 / 82.9 | 52.8 / 81.8 |
| SelaVPR | 75.6 / 90.3 | 62.1 / 78.8 |
| **TextInPlace** | **85.3 / 95.3** | **83.6 / 96.7** |
| **TextInPlace-L** | **86.0 / 96.1** | **84.0 / 98.5** |

**The three easier floors, each tested alone** (Recall@1 / Recall@5)

| Method | Floor 1 | Floor 2 | Floor 4 |
|---|---|---|---|
| NetVLAD | 82.5 / 92.9 | 79.8 / 92.9 | 76.7 / 93.9 |
| SFRS | 86.1 / 96.4 | 89.7 / 98.4 | 84.9 / 95.1 |
| CosPlace | 85.0 / 97.1 | 82.6 / 93.3 | 81.2 / 95.9 |
| EigenPlaces | 88.6 / 96.8 | 90.1 / 98.0 | 85.3 / 97.1 |
| ConvAP | 85.7 / 98.2 | 85.0 / 94.9 | 88.6 / 94.7 |
| MixVPR | 89.3 / 97.9 | 85.8 / 98.0 | 86.9 / 98.0 |
| BoQ | 87.5 / 95.7 | 85.4 / 95.7 | 87.7 / 97.1 |
| DINOv2-BoQ | 89.3 / 96.8 | 88.5 / 98.0 | 89.0 / 98.4 |
| SALAD | 87.5 / 95.4 | 83.4 / 94.9 | 88.6 / 98.8 |
| CricaVPR | 86.1 / 97.5 | 84.2 / 94.5 | 85.3 / 96.7 |
| Patch-NV | 90.7 / 95.0 | 90.5 / 96.8 | 84.9 / 95.5 |
| TransVPR | 85.4 / 95.0 | 85.8 / 94.9 | 82.4 / 92.4 |
| R2Former | 73.3 / 93.9 | 83.8 / 96.0 | 68.6 / 88.2 |
| SelaVPR | 85.4 / 95.4 | 76.3 / 88.5 | 79.6 / 93.1 |
| **TextInPlace** | **92.9** / 96.8 | **97.2 / 100.0** | **89.0** / 94.7 |
| **TextInPlace-L** | **92.9** / 97.1 | 96.4 / 99.6 | **89.0** / 97.6 |

**TextLCD** (Table III; sequences seq1, seq2, seq4; the first part of each trajectory is the database, the later overlapping part gives one query every 3 seconds, so a query may contain no text)

| Method | seq1 indoor corridor | seq2 indoor corridor | seq4 semi-indoor corridor |
|---|---|---|---|
| Patch-NV | 75.7 / 87.6 | 69.6 / 83.7 | 93.0 / 93.0 |
| SALAD | 80.4 / 85.0 | 56.0 / 66.7 | 84.5 / 90.1 |
| BoQ | 84.1 / 88.8 | 71.6 / 77.3 | 93.0 / 94.0 |
| **TextInPlace** | 83.2 / 88.8 | 77.3 / 81.6 | 93.0 / 93.0 |

![Figure 5, right half (TextLCD). Same layout as the left half. The queries are close-ups of office doors whose only difference is the name plate: "B1c - 101", "B1c - 100", "B1c - 94". Without re-ranking the top-1 is another door ("B1c - 97", "B1c - 102", "B1c - 92", red). With re-ranking the door with the same plate is found (green). (From the paper.)](fig7.jpg)

**Ablation: what does each part add?** (Table V; Recall@1 / Recall@5, with the paper's gains over row 1)

| Re-rank | Fine-tune | Floor 5 | All |
|---|---|---|---|
| no | no | 59.5 / 80.7 | 67.7 / 83.8 |
| yes | no | 78.4 (+18.9) / 90.7 (+10.0) | 81.4 (+13.7) / 91.4 (+7.6) |
| no | yes | 72.9 (+13.4) / 93.7 (+13.0) | 72.5 (+4.8) / 89.4 (+5.6) |
| yes | yes | 83.6 (+24.1) / 96.7 (+16.0) | 85.4 (+17.7) / 93.9 (+10.1) |

**Ablation: which indoor dataset to fine-tune on?** (Table IV; Recall@1, no re-ranking)

| Fine-tuning data | Floor 5 | All |
|---|---|---|
| None (outdoor only) | 59.5 | 67.7 |
| NYC-Indoor | 46.1 | 59.6 |
| RISEdb | 55.8 | 56.0 |
| Naver Labs | 72.9 | 72.5 |

**Latency per query in ms** (Table VI; all-floors database)

| Method | Extraction | Retrieval | STS | Re-rank |
|---|---|---|---|---|
| BoQ + DG-Bridge Spotter, run separately | 7.7 | 2.9 | 165.7 | 0.1 |
| TextInPlace | 5.9 | 2.9 | 161.0 | 0.1 |
| TextInPlace-L | 5.9 | 2.9 | 161.0 | 962.8 |

How to read these numbers:

- **The headline gap is 17.9 points.** With all floors in one database, Recall@1 goes from 67.5 (BoQ, the best baseline) to 85.4. Recall@5 goes from 84.1 to 93.9.
- **Text re-ranking is most of the gain.** In the ablation, re-ranking alone adds 13.7 points of Recall@1 on "All" and fine-tuning alone adds 4.8. Even the non-fine-tuned model with re-ranking (81.4) beats every baseline, so the comparison is not won by indoor fine-tuning.
- **A bigger backbone does not fix aliasing.** DINOv2-BoQ (65.7) is below ResNet-50 BoQ (67.5), and SALAD and CricaVPR are lower still. The DINOv2 models were also tested at a lower resolution, which the paper does not separate from the backbone effect.
- **Local-feature re-ranking does not fix it either.** All four two-stage methods are below BoQ on "All" (56.7–65.0).
- **The gain is not uniform.** On Floor 4 Recall@1 is 89.0, a tie with DINOv2-BoQ, and Recall@5 (94.7) is below nine of the fourteen baselines. Floors 3 and 5 are where the method pulls far ahead.
- **TextLCD is a mixed result.** The paper reports a clear win on seq2 (+5.7 Recall@1 over BoQ). On seq1 TextInPlace is 0.9 below BoQ, on seq4 it ties at Recall@1 and is 1.0 lower at Recall@5, and on seq2 Patch-NV has the higher Recall@5 (83.7 vs 81.6). The paper calls seq1 and seq4 "comparable". Here the queries are sampled by time, not selected for text.
- **The LLM filter buys little and costs a lot.** TextInPlace-L is 0.7 points better at Recall@1 on "All" (86.1 vs 85.4) and slightly worse on Floor 2, and its re-ranking step takes 962.8 ms instead of 0.1 ms because it calls a remote API.
- **Fine-tuning data matters and can hurt.** NYC-Indoor and RISEdb lower Recall@1 on "All" from 67.7 to 59.6 and 56.0. Only Naver Labs helps. The paper reports this and does not explain it.
- **Parameter sharing saves 6.5 ms.** Extraction drops from 7.7 to 5.9 ms and STS from 165.7 to 161.0 ms. Adding the four columns (our sum) gives about 169.9 ms per query against 176.4 ms, a saving of about 4%. Text spotting is about 94–95% of the time either way.

## Limitations

The authors name one: text spotting is slow, and they suggest swapping in lighter detection and recognition modules. The rest is what we notice.

- **The queries were chosen to contain text.** In Maze-with-Text a text detector selects the query images. The 85.4% therefore answers "how well does it work when a sign is visible?", not "how well does it work along a whole route?". TextLCD, sampled every 3 seconds, gives much smaller gains.
- **One building.** Five floors of one teaching building, recorded by hand. Signs there are printed door numbers and floor marks. Nothing is known about other sign styles, other languages or dim light.
- **Exact string matching.** One misread character makes a match fail. The paper does not report how accurate the text spotter is on its images.
- **A candidate with no readable sign looks like a mismatch.** A correct candidate in which the sign is hidden or blurred scores 0, the same as a wrong candidate with a different number, and drops below any candidate that matched.
- **The digit rule is narrow.** It works where places are numbered. A shopping mall with shop names would need the LLM filter, which adds about a second per query and a network connection.
- **Baselines are not fine-tuned indoors**, and some run at lower resolution. The ablation softens the first point (see above), not the second.
- **No measured comparison with text-based methods.** TextPlace is not open-source, and the claim that TextInPlace "theoretically outperforms TextLCD" rests on an argument through SALAD's numbers, not on an experiment.
- **Missing details.** K for re-ranking, the distance threshold of Recall@K, the loss hyperparameters, where the backbone is cut, and whether the 161 ms covers the retrieved images or only the query. The released code would settle these.
- **Efficiency claim is thin.** The shared backbone is presented as a main contribution, yet it saves about 4% of the run time.

## Questions you might have

**Q. Why not just train a stronger descriptor, or use DINOv2?**
Because the images of two identical floors really are nearly identical, and a descriptor can only encode what is in the image. The paper's own table shows it: DINOv2-BoQ scores 65.7 and ResNet-50 BoQ 67.5 on the all-floors test. The information that separates the floors is in a few pixels of text, and a global descriptor trained for appearance averages those pixels away. Reading them explicitly is a different kind of evidence.

**Q. Local feature matching is the standard verification step. Why does it fail here?**
Geometric verification asks "do many local patches match in a consistent arrangement?". In a repeated corridor the answer is yes for the wrong floor too, since the doors, lights and pillars are in the same arrangement (Figure 1 b). The paper cites a benchmark showing that such checks give false positives under repetition, and its results agree: all four two-stage baselines are below one-stage BoQ on the all-floors test.

**Q. What happens when the query image has no text, or only useless text?**
The score has the number of query strings in its denominator, so it is undefined for an empty query set. The paper does not describe this case. Our reading is that re-ranking is skipped and the appearance ranking is returned, which fits the TextLCD results: there, queries often lack text and TextInPlace performs about like BoQ.

**Q. Is the "All" column the average of the five floors?**
No. Each floor column uses only that floor's queries and database. "All" searches one database of 8,540 images from all floors, so a query from floor 2 can be matched to floor 5. That is why most baselines score lower on "All" than on most single floors, and it is the number that reflects a robot that does not know which floor it is on.

**Q. How much of the improvement comes from the method and how much from indoor fine-tuning?**
The ablation separates them. From a base of 67.7 Recall@1 on "All", fine-tuning alone gives 72.5 and text re-ranking alone gives 81.4. Together they give 85.4. So roughly three quarters of the gain is text.

**Q. When would I need the LLM filter instead of the digit rule?**
When the text that identifies a place has no digits (a shop name, a lab name), or when digits appear in text that does not identify a place (a phone number on a fire hydrant label, as "12345" in the prompt). In the paper's building, numbered doors dominate and the LLM adds only 0.7 points of Recall@1 for almost a second of latency.

**Q. What would I need to run this myself?**
The code, the dataset and the trained models are released. At run time you need a GPU (the paper measures about 170 ms per query on an RTX 3090, our sum of the four stages), a database of images with known positions, and text in the scene. Our reading is that the text of database images can be extracted once offline, so the per-query cost is one pass of the text spotter; the paper does not say so explicitly.

## Practical lens

**Where it fits a parking stack.** This is a loop closure and relocalization aid for exactly the environment that hurts parking localization most: GNSS-denied garages with repetitive pillars and parking lines. Garages are full of place-identifying text: level signs, pillar codes, and slot numbers. A text check behind place recognition would act as a veto on cross-level and next-aisle loop closures before they reach the pose graph. It is an add-on, not a replacement: it needs a retrieval front end, and it only decides between candidates that front end already found.

**What would break on a real car.**

- **AVM images are not corridor photos.** The text spotter is trained on ordinary perspective images. AVM bird's-eye images are warped by the fisheye projection and the ground-plane assumption, the same distortion that AVM SLAM with weighted GICP (Sensors 2023) had to work around. Text painted on the floor also appears at any rotation, and upside down half the time. Expect recognition accuracy well below what the paper enjoys.
- **Text that is everywhere.** "B2" identifies a level, not a position. Slot numbers are unique but are covered whenever a car is parked on them. The digit rule would also keep speed-limit and height-limit signs, which repeat on every level.
- **Exact matching with OCR errors.** Motion blur, dim light and reflections on a painted floor will produce one-character errors, and the score counts those as mismatches.
- **Compute.** 161 ms on an RTX 3090 for text spotting is far from an onboard budget. It could run only on keyframes that are loop closure candidates, not on every frame.
- **Parked cars change appearance.** The retrieval stage must still put the right image in the top-K when half the scene is different cars. The paper's two runs per floor do not test that.

**What you could try in a week.** Drive a front camera through two or three levels of a garage twice. Run the released model as is and report four numbers on cross-level queries: Recall@1 of the descriptor alone, Recall@1 with text re-ranking, the share of frames in which any discriminative text is read, and the share of read strings that are correct. Then try the cheapest possible integration: use text only as a veto, rejecting a loop closure candidate when both images contain level or pillar text and the strings disagree. That needs no ranking logic and directly targets the catastrophic error.

**Paper opportunity.** Two gaps are open. First, the paper never puts text verification inside a SLAM back end; "text veto for loop closure in multi-level garages", measured by map consistency and not by Recall@1, would be a robust-SLAM paper. Second, nobody reads ground text in AVM images for place recognition. Slot numbers seen from above are a natural landmark for AVM-based SLAM, and making a recognizer robust to AVM distortion and arbitrary rotation is a concrete, publishable problem. The score itself could also be made honest about uncertainty: treat "no text read" differently from "different text read", and use string edit distance in place of exact match.

## Key terms

- **Visual place recognition (VPR)**: finding the database image taken at the same place as the query image.
- **Global descriptor**: one vector that summarizes a whole image, compared by distance for retrieval.
- **Perceptual aliasing**: different places that look the same to the sensor.
- **Recall@K**: the share of queries with at least one correct image among the top K results.
- **BoQ (Bag-of-Queries)**: an aggregation layer in which learned query vectors read the feature map through cross-attention.
- **Scene text spotting (STS)**: detecting text boxes in an image and recognizing the characters in them.
- **Discriminative text**: text that identifies one place (a room number), as opposed to text found everywhere ("Exit").
- **Re-ranking**: reordering the top-K retrieved candidates with a second, more specific test.
- **Multi-similarity loss**: a metric-learning loss that pulls same-place descriptors above a similarity threshold and pushes different-place descriptors below it.
