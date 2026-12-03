from robot_host.sign_check import MIN_FEEDBACK_RPM, describe, summarize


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
