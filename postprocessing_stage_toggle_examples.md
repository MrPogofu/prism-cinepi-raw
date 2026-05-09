# Post-Processing Stage Toggle Examples

This file shows how to enable or disable each registered post-processing stage using Redis.

The app listens on the `cp_controls` pub/sub channel and expects keys of the form:

```text
postprocessing:<stage_name>
```

Each key should be set to `1` to enable or `0` to disable the stage.
Then publish the key name on `cp_controls`.

## Generic toggle command

```bash
redis-cli SET postprocessing:<stage_name> 1
redis-cli PUBLISH cp_controls postprocessing:<stage_name>
```

```bash
redis-cli SET postprocessing:<stage_name> 0
redis-cli PUBLISH cp_controls postprocessing:<stage_name>
```

## Available stage names

| Stage name | Description |
|------------|-------------|
| `annotate_cv` | Add text annotation to frames |
| `face_detect_cv` | Perform face detection and annotate faces |
| `hdr` | HDR / dynamic range compression processing |
| `motion_detect` | Motion detection on low-resolution frames |
| `negate` | Invert the image colors |
| `object_detect_draw_cv` | Draw object detection results on frames |
| `object_detect_tf` | Run TensorFlow object detection |
| `object_classify_tf` | Run TensorFlow image classification |
| `plot_pose_cv` | Visualize pose estimation results |
| `pose_estimation_tf` | Run TensorFlow pose estimation |
| `segmentation_tf` | Run TensorFlow segmentation |
| `sobel_cv` | Apply Sobel edge detection |
| `focus_peaking` | Highlight focus edges in red |

## Example commands for every stage

```bash
redis-cli SET postprocessing:annotate_cv 1
redis-cli PUBLISH cp_controls postprocessing:annotate_cv

redis-cli SET postprocessing:face_detect_cv 1
redis-cli PUBLISH cp_controls face_detect_cv

redis-cli SET postprocessing:hdr 1
redis-cli PUBLISH cp_controls postprocessing:hdr

redis-cli SET postprocessing:motion_detect 1
redis-cli PUBLISH cp_controls postprocessing:motion_detect

redis-cli SET postprocessing:negate 1
redis-cli PUBLISH cp_controls postprocessing:negate

redis-cli SET postprocessing:object_detect_draw_cv 1
redis-cli PUBLISH cp_controls postprocessing:object_detect_draw_cv

redis-cli SET postprocessing:object_detect_tf 1
redis-cli PUBLISH cp_controls postprocessing:object_detect_tf

redis-cli SET postprocessing:object_classify_tf 1
redis-cli PUBLISH cp_controls postprocessing:object_classify_tf

redis-cli SET postprocessing:plot_pose_cv 1
redis-cli PUBLISH cp_controls postprocessing:plot_pose_cv

redis-cli SET postprocessing:pose_estimation_tf 1
redis-cli PUBLISH cp_controls postprocessing:pose_estimation_tf

redis-cli SET postprocessing:segmentation_tf 1
redis-cli PUBLISH cp_controls postprocessing:segmentation_tf

redis-cli SET postprocessing:sobel_cv 1
redis-cli PUBLISH cp_controls postprocessing:sobel_cv

redis-cli SET postprocessing:focus_peaking 1
redis-cli PUBLISH cp_controls postprocessing:focus_peaking
```

To disable a stage, replace `1` with `0`.
