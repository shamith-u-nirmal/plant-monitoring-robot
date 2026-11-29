# Model weights

The trained classifier (`best.pt`, about 20 MB) is not stored in the repository.

Download it from this repo's **Releases** page (`best.pt` attached to the latest release) and save it here as:

```
models/best.pt
```

Then start the laptop server with `python laptop_server.py --model ../models/best.pt` from the `laptop` folder.

- Model: Ultralytics YOLO26m classification (`yolo26m-cls`), input 224 x 224
- Classes: 35 (7 eggplant, 8 chilli, 20 tomato). The server reads the class names from the model file itself.

Classes:

1. Augmented Eggplant Healthy Leaf
2. Augmented Eggplant Insect Pest Disease
3. Augmented Eggplant Leaf Spot Disease
4. Augmented Eggplant Mosaic Virus Disease
5. Augmented Eggplant Small Leaf Disease
6. Augmented Eggplant White Mold Disease
7. Augmented Eggplant Wilt Disease
8. Chilli Anthracnos
9. Chilli Damping_Off
10. Chilli Leaf_Curl_Virus
11. Chilli Leaf_Spot
12. Chilli Veinal_Mottle_Virus
13. Chilli Whitefly
14. Chilli Yellowish
15. Chilli healthy
16. Tomato_Bacterial_spot
17. Tomato_Early_blight
18. Tomato_Late_blight
19. Tomato_Leaf_Mold
20. Tomato_Septoria_leaf_spot
21. Tomato_Spider_mites_Two_spotted_spider_mite
22. Tomato Rotten
23. Tomato Tomato_YellowLeaf Curl_Virus
24. Tomato Tomato_mosaic_virus
25. Tomato bacterial_spot
26. Tomato early_blight
27. Tomato healthy
28. Tomato late_blight
29. Tomato leaf_mold
30. Tomato mosaic_virus
31. Tomato septoria_leaf_spot
32. Tomato spider_mites_(two_spotted_spider_mite)
33. Tomato target_spot
34. Tomato yellow_leaf_curl_virus
35. Tomato_healthy

The Pi can also run an NCNN export offline (`pi/leaf_classifier.py`, folder set by `LEAF_MODEL_DIR`). Export with:

```bash
yolo export model=models/best.pt format=ncnn imgsz=224
```
