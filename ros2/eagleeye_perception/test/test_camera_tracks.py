from types import SimpleNamespace

from eagleeye_perception.camera_tracks_node import camera_targets


def test_three_cars_keep_distinct_camera_ids():
    detections = [
        SimpleNamespace(track_id=index, class_id=class_id,
                        bbox=SimpleNamespace(x1=index * 10, y1=20, x2=index * 10 + 8, y2=40))
        for index, class_id in enumerate((2, 2, 2, 7), start=1)
    ]
    frame = SimpleNamespace(image_width=1920, image_height=1080, detections=detections)

    assert camera_targets(frame) == {
        'image_width': 1920,
        'image_height': 1080,
        'targets': [
            {'track_id': f'CAM-{index}', 'bbox': [index * 10, 20, index * 10 + 8, 40]}
            for index in range(1, 4)
        ],
    }
