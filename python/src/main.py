import time
import logging
import argparse
import numpy as np
from util import latlon_array_to_utm
from pathlib import Path
from numpy.typing import NDArray
from scipy.interpolate import interp1d
from config import DIST_MAX, LIDAR_GNSS_OFFSETS, LIVOX_RAW_FRAME_SIZE, OUSTER_RAW_FRAME_SIZE


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Georeference and reconstruct LiDAR point clouds using IMU and GNSS data.')
    parser.add_argument('lidar_model', type=str.lower, choices=['ouster', 'livox'], help='LiDAR model used to capture the data')
    parser.add_argument('track_type', type=str.lower, choices=['go', 'back', 'loop'], help='Track type of the captured data')
    parser.add_argument('--data-dir', default='../..',
                        help="Directory containing the '<lidar_model>/<track_type>' sensor data (default: %(default)s)")
    parser.add_argument('--out-dir', default='../../results/python/pointcloud',
                        help='Directory where the resulting point clouds will be written (default: %(default)s)')
    return parser.parse_args()


def frame_size_for(lidar_model: str) -> int:
    return LIVOX_RAW_FRAME_SIZE if lidar_model == 'livox' else OUSTER_RAW_FRAME_SIZE


logger = logging.getLogger(__name__)


def configure_logging() -> None:
    logging.basicConfig(level=logging.INFO,
                        format='%(asctime)s - %(levelname)s - %(message)s',
                        filename='lidar_processing.log')


def gnss_columns(gnss_data: NDArray[np.float64]) -> tuple:
    """(longitude, latitude) column indices: exports exist with both orders. In the
    study area latitude (~41) is always far larger than longitude (~0)."""
    lat = 1 if abs(np.median(gnss_data[:, 1])) > abs(np.median(gnss_data[:, 2])) else 2
    return 3 - lat, lat


def transform_gnss_data(data_dir: Path, track_type: str) -> NDArray[np.float64]:
    try:
        gnss_data = np.loadtxt(data_dir / f'gnss_{track_type}.txt', skiprows=1, dtype=np.float64)

        lon, lat = gnss_columns(gnss_data)
        easting, northing = latlon_array_to_utm(gnss_data[:, lon], gnss_data[:, lat])

        gnss_data[:, 1] = easting
        gnss_data[:, 2] = northing

        if not is_strictly_increasing(gnss_data[:, 0]):
            logger.warning('GNSS timestamps are not strictly increasing')
            gnss_data = gnss_data[np.argsort(gnss_data[:, 0])]

        logger.info(f'Loaded {len(gnss_data)} GNSS points')
        return gnss_data
    except Exception as e:
        logger.error(f'Error transforming GNSS data: {e}')
        raise


def segment_into_frames(points: NDArray[np.float64], frame_size: int) -> list:
    num_frames = len(points) // frame_size
    remainder = len(points) % frame_size

    frames = [points[i * frame_size:(i + 1) * frame_size] for i in range(num_frames)]

    if remainder > 0:
        frames.append(points[-remainder:])

    return frames


def transform_lidar_points(gnss_data: NDArray[np.float64], data_dir: Path, track_type: str, frame_size: int) -> NDArray[np.float64]:
    try:
        lidar_points = np.loadtxt(data_dir / f'lidar_{track_type}.txt', skiprows=1, dtype=np.float64)
        lidar_points = lidar_points[(lidar_points[:, 0] <= gnss_data[-1, 0]) &
                                   (lidar_points[:, 0] >= gnss_data[0, 0])]

        lidar_frames = segment_into_frames(lidar_points, frame_size)

        # A plain np.array(lidar_frames, dtype=object) silently broadcasts into a
        # regular numeric array (losing the per-frame structure) whenever every
        # frame happens to have the same length, e.g. exactly one frame. Building
        # the object array by explicit assignment avoids that.
        frames_array = np.empty(len(lidar_frames), dtype=object)
        for i, frame in enumerate(lidar_frames):
            frames_array[i] = frame

        logger.info(f'Split LiDAR data into {len(frames_array)} frames')
        return frames_array
    except Exception as e:
        logger.error(f'Error transforming LiDAR points: {e}')
        raise RuntimeError()


def is_strictly_increasing(arr: NDArray[np.float64]) -> np.bool:
    return np.all(np.diff(arr) > 0)


def transform_points(lidar_points: NDArray[np.float64], imu_data: NDArray[np.float64], 
                                timestamps_seconds: NDArray[np.float64], gnss_x, gnss_y, gnss_z):    

    imu_timestamps = imu_data[:, 0]

    pitch_interp = interp1d(imu_timestamps, imu_data[:, 2], 
                            bounds_error=False, fill_value='extrapolate')
    yaw_interp   = interp1d(imu_timestamps, imu_data[:, 3], 
                            bounds_error=False, fill_value='extrapolate')
    
    pitch = pitch_interp(timestamps_seconds)
    yaw   = yaw_interp(timestamps_seconds)

    cos_yaw = np.cos(np.radians(yaw))
    sin_yaw = np.sin(np.radians(yaw))
    cos_pitch = np.cos(np.radians(pitch))
    sin_pitch = np.sin(np.radians(pitch))

    x = lidar_points[:, 1]
    y = lidar_points[:, 2]
    z = lidar_points[:, 3]

    x_transformed = (x * cos_yaw * cos_pitch - y * sin_yaw + z * cos_yaw * sin_pitch) + gnss_y
    
    y_transformed = (x * sin_yaw * cos_pitch + y * cos_yaw + z * sin_yaw * sin_pitch) + gnss_x
    
    z_transformed = (-x * sin_pitch + z * cos_pitch) + gnss_z
    
    transformed_points = lidar_points.copy()
    transformed_points[:, 1:4] = np.column_stack((x_transformed, y_transformed, z_transformed))
    
    return transformed_points



def get_pointcloud_with_imu(frame_idx: int, lidar_frame: NDArray[np.float64], imu_data: NDArray[np.float64],
                            gnss_data: NDArray[np.float64], lidar_model: str, result_dir: Path):
    start_time = time.time()
    try:

        valid_reads = np.linalg.norm(lidar_frame[:, 1:4], axis=1) < DIST_MAX

        filtered_lidar_frame_data = lidar_frame[valid_reads, :]
        logger.info(f'Frame {frame_idx}: {len(filtered_lidar_frame_data)}/{len(lidar_frame)} valid points')

        lidar_timestamps_seconds = filtered_lidar_frame_data[:, 0]
        gnss_timestamps_seconds  = gnss_data[:, 0]

        filtered_lidar_frame_data[:, 1:4] = filtered_lidar_frame_data[:, 1:4] + LIDAR_GNSS_OFFSETS[lidar_model]


        interp_x = interp1d(gnss_timestamps_seconds, gnss_data[:, 1], bounds_error=False, fill_value='extrapolate')
        interp_y = interp1d(gnss_timestamps_seconds, gnss_data[:, 2], bounds_error=False, fill_value='extrapolate')
        interp_z = interp1d(gnss_timestamps_seconds, gnss_data[:, 3], bounds_error=False, fill_value='extrapolate')
        
        gnss_x = interp_x(lidar_timestamps_seconds)
        gnss_y = interp_y(lidar_timestamps_seconds)
        gnss_z = interp_z(lidar_timestamps_seconds)

        rotated_lidar_data = transform_points(filtered_lidar_frame_data, imu_data, lidar_timestamps_seconds, gnss_x, gnss_y, gnss_z)


        frame_data = np.column_stack((
            lidar_timestamps_seconds,
            np.full(len(lidar_timestamps_seconds), frame_idx), 
            rotated_lidar_data[:, 2], # Easting
            rotated_lidar_data[:, 1], # Northing
            rotated_lidar_data[:, 3],
            rotated_lidar_data[:, 4]
        ))

        with open(result_dir / f'point_cloud_{frame_idx}.txt', 'w') as pcf:
            pcf.write(f'{"Timestamp (s)".center(10)}\t{"Frame num.".center(10)}\t{"Easting (X)".center(10)}\t{"Northing (Y)".center(30)}\t'
                    f'{"Altitude (Z)".center(10)}\t{"Intensity".center(15)}\r\n'
            )
            for row in frame_data:
                pcf.write(
                    f'{row[0]}\t{int(row[1])}\t{row[2]}\t{row[3]}\t{row[4]}\t{row[5]}\r\n'
                )
        
        processing_time = time.time() - start_time
        logger.info(f'Processed frame {frame_idx} in {processing_time:.2f} seconds')
        
        return frame_data
        
    except Exception as e:
        logger.error(f'Error processing frame {frame_idx}: {e}')
        return None


def main():
    args        = parse_args()
    lidar_model = args.lidar_model
    track_type  = args.track_type
    data_dir    = Path(args.data_dir) / lidar_model / track_type
    result_dir  = Path(args.out_dir) / lidar_model / track_type
    frame_size  = frame_size_for(lidar_model)

    try:
        np.set_printoptions(suppress=True)

        result_dir.mkdir(parents=True, exist_ok=True)

        logger.info(f'Created directory: {result_dir}')

        logger.info('Loading sensor data...')

        imu_data     = np.loadtxt(data_dir / f'imu_{track_type}.txt', skiprows=1)
        gnss_data    = transform_gnss_data(data_dir, track_type)

        lidar_frames = transform_lidar_points(gnss_data, data_dir, track_type, frame_size)


        logger.info(f'IMU time range: {imu_data[0, 0]} to {imu_data[-1, 0]}')
        logger.info(f'LiDAR time range: {lidar_frames[0][0, 0]} to {lidar_frames[-1][-1, 0]}')
        logger.info(f'GNSS time range: {gnss_data[0, 0]} to {gnss_data[-1, 0]}')

        processed_frames = []

        for frame_idx, frame in enumerate(lidar_frames):
            logger.info(f'Processing frame {frame_idx + 1}/{len(lidar_frames)}')
            processed_frame = get_pointcloud_with_imu(frame_idx + 1, frame, imu_data, gnss_data, lidar_model, result_dir)

            if processed_frame is not None:
                processed_frames.append(processed_frame)

        logger.info(f'Processed {len(processed_frames)}/{len(lidar_frames)} frames successfully')

    except Exception as e:
        logger.error(f'Error in main function: {e}')

if __name__ == '__main__':
    configure_logging()
    start = time.time()
    main()
    elapsed = time.time() - start
    print(f'Duration of the program = {elapsed} seconds.')
