"""렉을 리프트 구간 안에서 든다 (2026-12-04).

사용자: "렉을 들수있는 위치가 포스트 뒤쪽 끝에서 65cm 만큼 안에서 들어야해 포스트 뒤끝에서 1cm 띄어두고
나머지에서 들게". 새 차체: 앞끝 +0.420, 포스트 뒤 면 = 앞끝 - 0.19 = +0.230, 그 뒤 65cm = 로봇 뒤끝.
"""
SPECS = {"ls_origin": {"depth": 0.566}, "lg_custom": {"depth": 0.574}, "und_1": {"depth": 0.685}}


def _n(ApiNode):
    n = ApiNode.__new__(ApiNode)
    n._cart_spec = lambda c: SPECS.get(c, {})
    return n


def test_racks_that_fit_the_lift_zone(ApiNode):
    n = _n(ApiNode)
    assert n._job_lift_zone_error("ls_origin") is None
    assert n._job_lift_zone_error("lg_custom") is None
    msg = n._job_lift_zone_error("und_1")
    assert msg and "들 수 없습니다" in msg


def test_rack_sits_post_clear_behind_post_inside_zone(ApiNode):
    """2026-12-04 포스트 ~ 렉 여유 1cm -> 3cm (사용자: \"1cm 공간에서 3cm 로 줘도 될듯\")."""
    n = _n(ApiNode)
    stop = n._job_post_stop("ls_origin") + ApiNode.JOB_POST_TRIM   # 실측 보정 전 모형 거리
    post_back = ApiNode.JOB_HALF_L - ApiNode.JOB_POST_FROM_FRONT
    rack_c = -stop                                          # 구동축 기준 렉 중심 x (뒤가 -)
    half = SPECS["ls_origin"]["depth"] / 2 + ApiNode.JOB_SHELF_PAST_LEG
    assert ApiNode.JOB_POST_CLEAR == 0.03
    assert abs((post_back - (rack_c + half)) - ApiNode.JOB_POST_CLEAR) < 1e-9   # 포스트와 3cm
    assert rack_c - half >= post_back - ApiNode.JOB_LIFT_ZONE - 1e-9  # 구간 안


def test_post_trim_goes_deeper_and_no_preflip(ApiNode):
    n = _n(ApiNode)
    assert ApiNode.JOB_PREFLIP_M == 0.0                      # 뒤집기로 앞으로 안 나옴
    assert 0.0 < n._job_post_stop("ls_origin") < 0.083        # 실측 보정만큼 더 들어감
