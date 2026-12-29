"""Synthetic wire records. Resolved translations are fixed expected values, never recomputed."""
ROLES = {"parentFrame": "world", "opticalFrames": {
    "sim": "xgc_world_camera_optical_frame", "phy": "usb_cam_optical_frame"}}


def uncalibrated(camera, resolution_id, target):
    return {"schemaVersion": 1, "resolutionId": resolution_id, "cameraName": camera,
            "targetCoordinates": {"frame": "world", "worldOffset": target},
            "status": "uncalibrated", "choiceMode": "auto", "globalAppliedRevision": 0}


def manual(camera, resolution_id, saved, target, original, resolved):
    return {"schemaVersion": 1, "resolutionId": resolution_id, "cameraName": camera,
            "targetCoordinates": {"frame": "world", "worldOffset": target},
            "sourceCoordinates": {"kind": "experiment-world", "frame": "world", "worldOffset": saved},
            "status": "manual", "choiceMode": "pose",
            "originalOpticalPose": {"translation": original, "quaternionXyzw": [0, 0, 0, 1]},
            "resolvedOpticalPose": {"translation": resolved, "quaternionXyzw": [0, 0, 0, 1]}}
