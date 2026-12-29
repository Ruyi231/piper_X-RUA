"""Public scene descriptions, independent of the wire models and simulator."""

SCENES = {
    'single_pick_place': {
        'title': '单臂抓放', 'kind': 'place',
        'goal': '用一只机械臂抓起橙色积木，放入收纳盒后松爪。',
    },
    'bimanual_handover': {
        'title': '双臂交接', 'kind': 'place',
        'goal': '左臂将积木交给右臂，右臂将它放入收纳盒。',
    },
    'gso_semantic_sorting': {
        'title': '家居分拣', 'kind': 'place',
        'goal': '从桌上选一件家居物品，放入收纳盒后松爪。',
    },
    'gso_bimanual_handover': {
        'title': '实物交接', 'kind': 'place',
        'goal': '左臂将巧克力礼盒交给右臂，右臂将它放入收纳盒。',
    },
    'gso_relayout': {
        'title': '桌面换位分拣', 'kind': 'place',
        'goal': '从桌面中央或右侧任选一件物品，放入左侧收纳盒。',
    },
    'push_target': {
        'title': '推盘入圈', 'kind': 'push',
        'goal': '沿桌面水平推动彩色圆盘，让它在绿色圈内停稳。',
    },
    'rail_slider': {
        'title': '滑轨拨动', 'kind': 'slide',
        'goal': '沿滑轨将滑块拨到绿色端点。',
    },
    'button_sequence': {
        'title': '顺序按键', 'kind': 'press',
        'goal': '先按蓝色按钮，再按橙色按钮，每次都要等按钮弹回。',
    },
    'kitchen_breakfast': {
        'title': '厨房 · 早餐摆盘', 'kind': 'arrange', 'environment': 'kitchen',
        'goal': '马克杯直立放上绿杯垫，巧克力放上白盘，避开中间的调味架。',
    },
    'kitchen_canister': {
        'title': '厨房 · 茶罐合盖', 'kind': 'stack', 'environment': 'kitchen',
        'goal': '将茶罐放到圆形隔热垫，把带钮的盖子对中盖稳。',
    },
    'pantry_drawer': {
        'title': '餐边柜 · 抽屉归置', 'kind': 'stow', 'environment': 'pantry',
        'goal': '拉开带橙色把手的抽屉，将饼干盒平放进抽屉，再关严。',
    },
    'pantry_shelf': {
        'title': '餐边柜 · 分层补货', 'kind': 'shelve', 'environment': 'pantry',
        'goal': '绿瓶直立放在高层圆垫上，带钮的香料盒从前方送入低层狭口格。',
    },
    'workshop_bridge': {
        'title': '工坊 · 搭建桥架', 'kind': 'span', 'environment': 'workshop',
        'goal': '两根立柱分别立在同色基座上，金色横梁转向后平稳跨接两柱。',
    },
    'workshop_keying': {
        'title': '工坊 · 定向嵌装', 'kind': 'fit', 'environment': 'workshop',
        'goal': '将两个带凸台的零件按各自槽口方向嵌入同色定位座，底面须贴合。',
    },
}
