# -*- coding: utf-8 -*-
"""관리 페이지의 정적 파일 — 화면과 코드가 갈리지 않았는지.

    cd ros2/eagleeye_scenario && python -m pytest test/test_web_static.py -v

브라우저 없이 볼 수 있는 것은 **이름이 맞는가** 까지다. `$('planAdd')` 가
`index.html` 에 없으면 그 버튼은 조용히 아무 일도 하지 않는다 — 오타 하나가
기능 하나를 통째로 죽이는데, 화면을 띄워 눌러 보기 전에는 드러나지 않는다.
"""
import io
import os
import re

STATIC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                      'eagleeye_scenario', 'web', 'static')


def _read(name):
    with io.open(os.path.join(STATIC, name), encoding='utf-8') as f:
        return f.read()


def test_every_element_the_code_looks_up_exists():
    js, html = _read('app.js'), _read('index.html')
    used = set(re.findall(r"\$\('([A-Za-z0-9_-]+)'\)", js))
    used |= set(re.findall(r"getElementById\('([A-Za-z0-9_-]+)'\)", js))
    have = set(re.findall(r'id="([A-Za-z0-9_-]+)"', html))
    assert used, '$(...) 를 하나도 못 찾았다 — 이 시험이 뜻을 잃었다'
    assert not (used - have), 'index.html 에 없는 id 를 찾는다: %s' % sorted(used - have)


def test_the_page_loads_the_script_and_the_style():
    html = _read('index.html')
    assert 'app.js' in html and 'style.css' in html


def test_signal_plan_card_is_wired():
    """신호 계획 카드. 만들고 · 시간을 정하고 · 타이머를 끄는 자리가 다 있어야 한다."""
    html, js = _read('index.html'), _read('app.js')
    for name in ('planTake', 'planAdd', 'planDraft', 'planLead', 'planHold',
                 'planWait', 'planTimer', 'planFromStop', 'signalPlans'):
        assert 'id="%s"' % name in html, '%s 칸이 없다' % name
    # 화면이 보내는 것과 서버가 받는 것(`config.normalize_signal_plan`)이 같아야 한다.
    for key in ('lead_m', 'hold_sec', 'max_wait_sec', 'timer', 'from_stop'):
        assert key in js, '계획을 보낼 때 %s 를 안 싣는다' % key


# ── 카드 접기 (S15P21A205-133) ──────────────────────────────
#
# 카드가 열 개라 다 펴 두면 오른쪽 패널을 계속 스크롤해야 한다. 제목을 눌러
# 접고, 접은 것은 브라우저가 기억한다.
def test_every_card_can_be_remembered():
    """접힘을 기억하려면 카드마다 열쇠가 있어야 한다 — id 없는 카드는 못 외운다."""
    html = _read('index.html')
    cards = re.findall(r'<div class="card"([^>]*)>', html)
    assert cards, '카드를 하나도 못 찾았다 — 이 시험이 뜻을 잃었다'
    without_id = [c for c in cards if 'id=' not in c]
    assert not without_id, 'id 없는 카드가 있다: %d 개' % len(without_id)


def test_folding_hides_the_body_but_keeps_the_title():
    css = _read('style.css')
    assert '.card.folded > :not(h2)' in css, '접어도 본문이 그대로 보인다'
    assert '.card h2' in css and 'cursor: pointer' in css, '제목이 손잡이로 안 보인다'


def test_the_title_is_reachable_without_a_mouse():
    js = _read('app.js')
    for token in ("role', 'button'", "tabindex', '0'", 'aria-expanded', 'onkeydown'):
        assert token in js, '키보드로 접을 수 없다: %s' % token


def test_only_a_person_folds_a_card():
    """알림이 떴다고 카드를 저절로 펴지 않는다.

    알림은 "떴다" 가 아니라 "떠 있다" 다 — 0.5초마다 다시 그리므로, 뜬 동안
    계속 펴면 사람이 접어도 다음 틱에 도로 펴진다. `신호 제어` 모드가 아닐 때
    신호등 카드가 그랬다.
    """
    js = _read('app.js')
    assert 'unfoldFor' not in js, '알림이 카드를 저절로 편다'
    assert js.count("classList.toggle('folded')") == 1, '접기를 건드리는 자리가 여럿이다'


def test_a_card_with_a_notice_is_marked():
    """접기가 알림을 삼키면 안 된다. 펴는 대신 제목 옆에 표를 낸다 —
    대량 수집의 확인 상자가 접힌 카드에 묻히면 시작이 먹통처럼 보인다."""
    js, css, html = _read('app.js'), _read('style.css'), _read('index.html')
    assert 'function refreshNoteMarks(' in js
    assert '.card.has-note h2::after' in css, '표를 낼 자리가 없다'
    assert '.card.note-ask h2::after' in css, '확인 대기와 경고가 같은 표다'
    # 훑는 대상은 카드 안의 알림 상자들이다. 이름이 갈리면 표가 안 난다.
    assert "querySelectorAll('.note, .confirm')" in js
    for name in ('runNote', 'signalNote', 'batchNote'):
        assert 'id="%s" class="note"' % name in html, '%s 가 알림 상자가 아니다' % name
    assert 'id="batchConfirm" class="confirm"' in html


def test_the_fold_state_is_not_in_the_scenario_config():
    """접기는 보는 사람의 취향이다. 설정에 넣으면 프리셋에 딸려 저장돼,
    남이 만든 시나리오를 불러올 때 내가 접어 둔 것까지 바뀐다."""
    js = _read('app.js')
    assert 'localStorage' in js
    assert '/api/config' not in js.split('function initFolds')[1].split('\n}')[0]
