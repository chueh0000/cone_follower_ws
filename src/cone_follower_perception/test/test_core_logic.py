import numpy as np
import pytest

from cone_follower_perception.core_logic import extract_depth_roi, project_pixel_to_3d

def test_extract_depth_roi_valid():
    # Create a dummy 100x100 depth map
    depth_map = np.ones((100, 100)) * 10.0  # Background is 10m away
    
    # Place a cone (closer object) in a bounding box
    bbox = [40, 50, 60, 90] # x_min, y_min, x_max, y_max
    
    # Fill the cone area with 5.0m
    depth_map[50:90, 40:60] = 5.0
    
    # Add some noise (NaNs) in the center pixel to test the single-pixel trap
    depth_map[70, 50] = np.nan
    
    # Calculate depth
    depth = extract_depth_roi(depth_map, bbox, roi_ratio=0.5)
    
    # The expected depth should be 5.0, filtering out the NaN
    assert np.isclose(depth, 5.0), f"Expected 5.0, got {depth}"

def test_extract_depth_roi_all_nan():
    depth_map = np.ones((100, 100)) * np.nan
    bbox = [40, 50, 60, 90]
    
    depth = extract_depth_roi(depth_map, bbox)
    assert np.isnan(depth)

def test_project_pixel_to_3d():
    u, v = 320, 240
    depth = 5.0
    fx, fy = 500.0, 500.0
    cx, cy = 320.0, 240.0
    
    # Center pixel should map to X=0, Y=0
    X, Y, Z = project_pixel_to_3d(u, v, depth, fx, fy, cx, cy)
    assert np.isclose(X, 0.0)
    assert np.isclose(Y, 0.0)
    assert np.isclose(Z, 5.0)
    
    # Pixel off-center
    u2, v2 = 420, 340 # 100 pixels right and down
    X2, Y2, Z2 = project_pixel_to_3d(u2, v2, depth, fx, fy, cx, cy)
    
    # X = (420 - 320) * 5.0 / 500.0 = 100 * 5 / 500 = 1.0
    # Y = (340 - 240) * 5.0 / 500.0 = 100 * 5 / 500 = 1.0
    assert np.isclose(X2, 1.0)
    assert np.isclose(Y2, 1.0)
    assert np.isclose(Z2, 5.0)


def test_extract_depth_roi_filters_zero_depths():
    depth_map = np.ones((100, 100), dtype=np.float32) * 6.0
    bbox = [40, 50, 60, 90]
    depth_map[70:90, 45:55] = 0.0  # Invalid zero pixels in ROI
    depth = extract_depth_roi(depth_map, bbox, roi_ratio=0.5)
    assert np.isnan(depth)

    depth_map[80:90, 45:55] = 4.5  # Mix of 0.0 and valid 4.5m
    depth2 = extract_depth_roi(depth_map, bbox, roi_ratio=0.5)
    assert np.isclose(depth2, 4.5)


def test_project_pixel_to_3d_perspective():
    # 120 deg HFOV at 1920x1080 -> fx = 960 / tan(60 deg)
    fx = fy = 960.0 / np.tan(np.radians(60.0))
    cx, cy = 960.0, 540.0

    # Place a point at 45 deg off-axis horizontally (nx = 1.0, ny = 0.0), planar Z = 5.0, X = 5.0
    # True Euclidean ray distance R = sqrt(5^2 + 5^2) = 5*sqrt(2)
    u = cx + fx
    v = cy
    ray_dist = 5.0 * np.sqrt(2.0)

    X, Y, Z = project_pixel_to_3d(u, v, ray_dist, fx, fy, cx, cy, is_perspective=True)
    assert np.isclose(X, 5.0, atol=1e-5)
    assert np.isclose(Y, 0.0, atol=1e-5)
    assert np.isclose(Z, 5.0, atol=1e-5)
    assert np.isclose(np.sqrt(X**2 + Y**2 + Z**2), ray_dist, atol=1e-5)
