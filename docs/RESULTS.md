# Per-class test results

Test set of 2105 images. Precision: of the images predicted as this class, the share that were correct. Recall: of the real images of this class, the share the model found. F1 combines the two (1.00 is perfect).

| Class | Test images | Predicted | Correct | Precision | Recall | F1 |
|---|---|---|---|---|---|---|
| Augmented Eggplant Healthy Leaf | 54 | 50 | 48 | 0.96 | 0.89 | 0.92 |
| Augmented Eggplant Insect Pest Disease | 77 | 79 | 72 | 0.91 | 0.94 | 0.92 |
| Augmented Eggplant Leaf Spot Disease | 90 | 99 | 86 | 0.87 | 0.96 | 0.91 |
| Augmented Eggplant Mosaic Virus Disease | 28 | 23 | 23 | 1.00 | 0.82 | 0.90 |
| Augmented Eggplant Small Leaf Disease | 12 | 14 | 12 | 0.86 | 1.00 | 0.92 |
| Augmented Eggplant White Mold Disease | 6 | 7 | 6 | 0.86 | 1.00 | 0.92 |
| Augmented Eggplant Wilt Disease | 50 | 50 | 49 | 0.98 | 0.98 | 0.98 |
| Chilli Anthracnos | 43 | 49 | 42 | 0.86 | 0.98 | 0.91 |
| Chilli Damping_Off | 16 | 15 | 14 | 0.93 | 0.88 | 0.90 |
| Chilli Leaf_Curl_Virus | 50 | 45 | 41 | 0.91 | 0.82 | 0.86 |
| Chilli Leaf_Spot | 50 | 56 | 50 | 0.89 | 1.00 | 0.94 |
| Chilli Veinal_Mottle_Virus | 200 | 200 | 200 | 1.00 | 1.00 | 1.00 |
| Chilli Whitefly | 50 | 51 | 50 | 0.98 | 1.00 | 0.99 |
| Chilli Yellowish | 50 | 58 | 47 | 0.81 | 0.94 | 0.87 |
| Chilli healthy | 188 | 187 | 183 | 0.98 | 0.97 | 0.98 |
| Tomato_Bacterial_spot | 60 | 39 | 23 | 0.59 | 0.38 | 0.46 |
| Tomato_Early_blight | 55 | 34 | 17 | 0.50 | 0.31 | 0.38 |
| Tomato_Late_blight | 66 | 46 | 24 | 0.52 | 0.36 | 0.43 |
| Tomato_Leaf_Mold | 55 | 89 | 51 | 0.57 | 0.93 | 0.71 |
| Tomato_Septoria_leaf_spot | 60 | 79 | 39 | 0.49 | 0.65 | 0.56 |
| Tomato_Spider_mites_Two_spotted_spider_mite | 58 | 40 | 18 | 0.45 | 0.31 | 0.37 |
| Tomato Rotten | 48 | 5 | 0 | 0.00 | 0.00 | 0.00 |
| Tomato Tomato_YellowLeaf Curl_Virus | 98 | 148 | 93 | 0.63 | 0.95 | 0.76 |
| Tomato Tomato_mosaic_virus | 37 | 45 | 35 | 0.78 | 0.95 | 0.85 |
| Tomato bacterial_spot | 53 | 70 | 31 | 0.44 | 0.58 | 0.50 |
| Tomato early_blight | 42 | 62 | 23 | 0.37 | 0.55 | 0.44 |
| Tomato healthy | 106 | 168 | 96 | 0.57 | 0.91 | 0.70 |
| Tomato late_blight | 52 | 68 | 26 | 0.38 | 0.50 | 0.43 |
| Tomato leaf_mold | 40 | 0 | 0 | n/a | 0.00 | 0.00 |
| Tomato mosaic_virus | 17 | 2 | 0 | 0.00 | 0.00 | 0.00 |
| Tomato septoria_leaf_spot | 49 | 31 | 10 | 0.32 | 0.20 | 0.25 |
| Tomato spider_mites_(two_spotted_spider_mite) | 49 | 75 | 30 | 0.40 | 0.61 | 0.48 |
| Tomato target_spot | 91 | 85 | 83 | 0.98 | 0.91 | 0.94 |
| Tomato yellow_leaf_curl_virus | 57 | 8 | 3 | 0.38 | 0.05 | 0.09 |
| Tomato_healthy | 48 | 28 | 28 | 1.00 | 0.58 | 0.74 |

**Overall:** 1553 of 2105 correct (73.8%). Eggplant 93.4%, chilli 96.9%, tomato 55.2%.

Several tomato classes appear twice under different names (for example `Tomato_Early_blight` and `Tomato early_blight`) because the tomato images came from two datasets. The model splits predictions between these duplicates, which is the main reason for the low tomato scores.
