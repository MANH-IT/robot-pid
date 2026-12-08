from robot_host.sign_check import (
    MIN_FEEDBACK_RPM,
    classify,
    describe,
    describe_classified,
    describe_proposal,
    propose_masks,
    read_masks,
    summarize,
)


def test_summarize_matches_positive_duty_and_rpm():
    result = summarize(1, 0.2, [0.0, 0.0, 5.0, 6.0])

    assert result["wheel"] == 1
    assert result["duty"] == 0.2
    assert result["mean_rpm"] == 5.5
    assert result["feedback"] is True
    assert result["matches"] is True


def test_summarize_detects_opposite_sign():
    result = summarize(2, 0.2, [-5.0, -6.0])

    assert result["matches"] is False
    assert "NGƯỢC DẤU" in describe(result)


def test_summarize_detects_missing_feedback():
    result = summarize(3, 0.2, [0.0, 0.0])

    assert result["feedback"] is False
    assert result["matches"] is False
    assert "KHÔNG CÓ PHẢN HỒI" in describe(result)


def test_summarize_accepts_negative_duty():
    result = summarize(4, -0.2, [-MIN_FEEDBACK_RPM - 1.0])

    assert result["matches"] is True


def test_classify_covers_all_direction_combinations():
    ok = classify(1, 0.2, [5.0, 6.0], True)
    assert ok["action"] == "OK"
    assert ok["ok"] is True
    assert not ok["motor_toggle"] and not ok["encoder_toggle"]

    encoder = classify(2, 0.2, [-5.0, -6.0], True)
    assert encoder["action"] == "ENCODER"
    assert encoder["encoder_toggle"] and not encoder["motor_toggle"]

    motor = classify(3, 0.2, [-5.0, -6.0], False)
    assert motor["action"] == "MOTOR"
    assert motor["motor_toggle"] and not motor["encoder_toggle"]

    both = classify(4, 0.2, [5.0, 6.0], False)
    assert both["action"] == "BOTH"
    assert both["motor_toggle"] and both["encoder_toggle"]


def test_classify_marks_no_feedback_and_cancel():
    no_feedback = classify(1, 0.2, [0.0], True)
    assert no_feedback["action"] == "NO_FEEDBACK"
    assert no_feedback["ok"] is False

    cancelled = classify(2, 0.2, [5.0], None)
    assert cancelled["action"] == "CANCELLED"
    assert cancelled["same_direction"] is None


def test_describe_classified_includes_action():
    result = classify(1, 0.2, [-5.0, -6.0], True)

    text = describe_classified(result)

    assert "ĐẢO ENCODER" in text
    assert "NGƯỢC DẤU" in text


def test_propose_masks_xors_tested_bits_and_keeps_untested():
    results = [
        classify(1, 0.2, [-5.0, -6.0], True),
        classify(2, 0.2, [-5.0, -6.0], False),
        classify(3, 0.2, [0.0], True),
    ]

    proposal = propose_masks(results, motor_mask=0x00, encoder_mask=0x0F)

    assert proposal["motor_mask"] == 0x02
    assert proposal["encoder_mask"] == 0x0E
    assert proposal["tested"] == [1, 2]
    assert proposal["untested"] == [3, 4]
    text = describe_proposal(proposal)
    assert "0x00u -> 0x02u" in text
    assert "0x0Fu -> 0x0Eu" in text
    assert "CHƯA THỬ: B3, B4" in text


def test_read_masks_matches_repo_board_header():
    assert read_masks() == (0x00, 0x0F)


def test_read_masks_parses_file_and_falls_back(tmp_path):
    board = tmp_path / "board.h"
    board.write_text(
        "#define MOTOR_INVERT_MASK   0x05u\n#define ENCODER_INVERT_MASK 0x0Au\n",
        encoding="utf-8",
    )

    assert read_masks(board) == (0x05, 0x0A)
    assert read_masks(tmp_path / "missing.h") == (0x00, 0x00)
