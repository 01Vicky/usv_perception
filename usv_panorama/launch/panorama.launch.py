from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _profile_dir(profile):
    p = Path(profile).expanduser()
    if p.is_absolute() or "/" in profile:
        candidates = [p]
    else:
        package_source = Path(__file__).resolve().parents[1]
        candidates = [package_source / "profiles" / profile]
        try:
            package_share = Path(get_package_share_directory("usv_panorama"))
            candidates.append(package_share / "profiles" / profile)
        except Exception:
            pass
    for candidate in candidates:
        if candidate.is_dir():
            return candidate.resolve()
    raise RuntimeError(
        f"panorama profile not found: {profile}; "
        "expected usv_panorama/profiles/<profile> or share/usv_panorama/profiles/<profile>"
    )


def _pick_one(directory, pattern):
    matches = sorted(directory.glob(pattern))
    if len(matches) != 1:
        raise RuntimeError(
            f"expected exactly one {pattern} in {directory}, found {len(matches)}"
        )
    return matches[0]


def _launch_setup(context, *args, **kwargs):
    profile = LaunchConfiguration("profile").perform(context).strip()
    params_file = LaunchConfiguration("params_file").perform(context).strip()
    calib_json = LaunchConfiguration("calib_json").perform(context).strip()

    if profile:
        profile_dir = _profile_dir(profile)
        if not params_file:
            params_file = str(_pick_one(profile_dir, "panorama_*.yaml"))
        if not calib_json:
            calib_json = str(_pick_one(profile_dir, "panorama_extrinsics_*.json"))

    if not params_file:
        params_file = str(
            Path(get_package_share_directory("usv_panorama")) / "config" / "panorama.yaml"
        )

    params_file = str(Path(params_file).expanduser())
    parameters = [params_file]
    if calib_json:
        parameters.append({"calib_json": str(Path(calib_json).expanduser())})

    return [
        Node(
            package="usv_panorama",
            executable="panorama_node",
            name="panorama_node",
            output="screen",
            parameters=parameters,
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "profile",
            default_value="",
            description=(
                "Machine profile name or directory, e.g. realboat_m8_20261211. "
                "Resolved from usv_panorama/profiles or the installed share."
            ),
        ),
        DeclareLaunchArgument(
            "params_file",
            default_value="",
            description="Explicit panorama parameter YAML; overrides profile YAML.",
        ),
        DeclareLaunchArgument(
            "calib_json",
            default_value="",
            description="Explicit panorama extrinsics JSON; overrides profile JSON.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
