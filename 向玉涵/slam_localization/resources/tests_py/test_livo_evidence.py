"""Evidence must remain correct when binaries/checkouts are independently swapped."""
import json
from pathlib import Path

import pytest

from robocon_core.livo_evidence import (VisualUpdateAccumulator, build_identity, motion_summary,
                                       sha256, source_files, timing_summary, visual_update_summary)


def built_snapshot(tmp_path):
    source = tmp_path / "source"
    (source / "src").mkdir(parents=True)
    (source / "include").mkdir()
    (source / "CMakeLists.txt").write_text("project(fast_livo)\n")
    (source / "package.xml").write_text("<package/>\n")
    (source / "src/main.cpp").write_text("int main() { return 0; }\n")
    executable = tmp_path / "fastlivo_mapping"
    executable.write_bytes(b"synthetic executable identity only")
    manifest = {"executable_sha256": sha256(executable), "source_root": str(source),
                "source_files_sha256": source_files(source),
                "source_identities": {"FAST-LIVO2-ROS2": {"patch_sha256": "patch-at-build"}}}
    executable.with_name(executable.name + ".build.json").write_text(json.dumps(manifest))
    return source, executable


def test_legacy_binary_does_not_claim_mutable_checkout_as_its_source(tmp_path):
    executable = tmp_path / "old-binary"
    executable.write_bytes(b"old")
    markers = {"FAST-LIVO2-ROS2": {"patch_sha256": "new-checkout"}}
    actual = build_identity(executable, markers)
    assert actual["source_identity_verified"] is False
    assert actual["source_identities"] is None
    assert actual["observed_checkout_markers_not_build_proof"] == markers


def test_manifest_uses_bound_snapshot_even_when_unrelated_checkout_changes(tmp_path):
    _, executable = built_snapshot(tmp_path)
    actual = build_identity(executable, {"unrelated": "different-checkout"})
    assert actual["source_identity_verified"] is True
    assert actual["source_identities"]["FAST-LIVO2-ROS2"]["patch_sha256"] == "patch-at-build"


def test_replaced_binary_is_rejected_before_replay(tmp_path):
    _, executable = built_snapshot(tmp_path)
    executable.write_bytes(b"replacement binary")
    with pytest.raises(ValueError, match="executable"):
        build_identity(executable, {})


@pytest.mark.parametrize("operation", ["modified", "added"])
def test_modified_or_new_compilation_unit_invalidates_source_proof(tmp_path, operation):
    source, executable = built_snapshot(tmp_path)
    path = source / "src" / ("main.cpp" if operation == "modified" else "extra.cpp")
    path.write_text("int changed = 1;\n")
    with pytest.raises(ValueError, match="snapshot changed"):
        build_identity(executable, {})


def test_runtime_logs_do_not_invalidate_compiled_source_snapshot(tmp_path):
    source, executable = built_snapshot(tmp_path)
    (source / "Log").mkdir()
    (source / "Log/imu.txt").write_text("runtime IMU samples")
    assert build_identity(executable, {})["source_identity_verified"] is True


def test_divergent_trajectory_has_visible_motion_metrics_but_no_accuracy_claim():
    data = [[10., 0., 0., 0., 0., 0., 0., 1.],
            [10.05, 1., 0., 0., 0., 0., 0., 1.],
            [10.1, 12.7, 0., 0., 0., 0., 0., 1.]]
    actual = motion_summary(data)
    assert actual["max_radius_m"] == pytest.approx(12.7)
    assert actual["path_length_m"] == pytest.approx(12.7)
    assert actual["max_linear_speed_mps"] == pytest.approx(234.)
    assert actual["accuracy_evaluated"] is False


def test_timing_diagnostics_distinguish_no_trace_from_zero_future_points():
    assert timing_summary("normal output")["instrumented"] is False
    log = ("[ROBOCON_CUT] stamp=1 points=100 future_points=30 max_future_ms=57.2\n"
           "[ROBOCON_CUT] stamp=2 points=100 future_points=0 max_future_ms=0\n"
           "[ROBOCON_PROP] mode=1 samples=1 member=-1 begin=1 end=1.001 max_dt=0\n")
    actual = timing_summary(log)
    assert actual["groups_with_future_points"] == 1
    assert actual["future_points_total"] == 30
    assert actual["max_future_ms"] == 57.2
    assert actual["max_absolute_integration_dt_s"] == 0.
    assert actual["initial_propagation"][0]["samples"] == "1"


def test_retrieved_candidates_do_not_claim_actual_visual_updates():
    actual = visual_update_summary("[ VIO ] Retrieve 123 points from visual sparse map\n")
    assert actual["instrumented"] is False
    assert actual["accepted_update_iterations"] == 0
    assert actual["frames_with_accepted_update"] == 0


def test_visual_iterations_are_grouped_by_frame_and_zero_information_is_visible():
    log = ("[ VIO ] Retrieve 1 points from visual sparse map\n"
           "[ROBOCON_VIO] level=3 iteration=0 measurements=64 accepted=1 hessian_trace=100 translation_step_m=0.01 rotation_step_rad=0.001\n"
           "[ROBOCON_VIO] level=2 iteration=0 measurements=64 accepted=1 hessian_trace=50 translation_step_m=0.02 rotation_step_rad=0.002\n"
           "[ VIO ] Retrieve 1 points from visual sparse map\n"
           "[ROBOCON_VIO] level=3 iteration=0 measurements=64 accepted=1 hessian_trace=0 translation_step_m=0 rotation_step_rad=0\n"
           "[ VIO ] Retrieve 0 points from visual sparse map\n")
    actual = visual_update_summary(log)
    assert actual["instrumented"] is True
    assert actual["accepted_update_iterations"] == 3
    assert actual["frames_with_accepted_update"] == 2
    assert actual["frames_with_nonzero_image_information"] == 1
    assert actual["accepted_pixel_measurements_over_iterations"] == 192
    assert actual["max_translation_step_m"] == 0.02


def test_incremental_visual_summary_preserves_frames_across_log_reads():
    chunks = [
        '[ VIO ] Retrieve 12 points from visual sparse map\n',
        '[ROBOCON_VIO] level=3 iteration=0 measurements=64 accepted=1 hessian_trace=0 translation_step_m=0.01 rotation_step_rad=0.001\n',
        '[ROBOCON_VIO] level=2 iteration=1 measurements=32 accepted=1 hessian_trace=10 translation_step_m=0.02 rotation_step_rad=0.002\n',
        '[ VIO ] Retrieve 5 points from visual sparse map\n',
        '[ROBOCON_VIO] level=1 iteration=0 measurements=16 accepted=1 hessian_trace=0 translation_step_m=0 rotation_step_rad=0\n',
    ]
    accumulator = VisualUpdateAccumulator()
    for chunk in chunks:
        accumulator.feed(chunk)
    assert accumulator.summary() == visual_update_summary(''.join(chunks))
    assert accumulator.summary()['frames_with_accepted_update'] == 2
    assert accumulator.summary()['frames_with_nonzero_image_information'] == 1
    before = accumulator.summary()
    accumulator.feed('')
    assert accumulator.summary() == before


def test_rolled_back_iteration_does_not_count_as_committed_frame():
    event = "[ROBOCON_VIO] level=1 iteration=0 measurements=64 accepted=1 hessian_trace=10 translation_step_m=0.01 rotation_step_rad=0.001\n"
    report = VisualUpdateAccumulator()
    for decision in [0, 1]:
        report.feed("[ VIO ] Retrieve 1 points from visual sparse map\n" + event)
        report.feed(f"[ROBOCON_VIO_FRAME] committed={decision} pose_d2=1\n")
    summary = report.summary()
    assert summary["frames_with_accepted_iteration"] == summary["frame_commit_decisions"] == 2
    assert summary["frames_with_accepted_update"] == summary["frames_with_nonzero_image_information"] == 1
