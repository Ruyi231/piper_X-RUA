"""Stable labels and table coordinates in metres, shared by both drivers."""
GSO_LAYOUTS = {
    'gso_semantic_sorting': {
        'cocoa': ('黄色可可粉罐', 0., .20),
        'blue_mug': ('蓝绿马克杯', -.095, .065),
        'orange_figure': ('橙色机器人', .02, -.035),
    },
    'gso_bimanual_handover': {'chocolates': ('巧克力礼盒', 0., .20)},
}

# Layout metadata belongs to reset/visualization, never to RUA target selection.
GSO_LAYOUTS['gso_relayout'] = {
    'teal_bowl': ('青色小碗', -.040, -.015),
    'chocolates': ('巧克力礼盒', .010, -.200),
}
GSO_BINS = {'gso_relayout': (.005, .206)}
GSO_HOMES = {
    'gso_semantic_sorting': {'left': (0., .20, .17), 'right': (.02, -.055, .17)},
    'gso_relayout': {'left': (-.040, .025, .175), 'right': (.015, -.255, .180)},
}

# Physical task layouts, never inputs to the planning or skill layer.
# Labels and initial table XY (metres) are shared with the display-only mock.
WORK_ITEMS = {
    'kitchen_breakfast': {
        'blue_mug': ('蓝绿马克杯', .030, .110),
        'chocolates': ('巧克力礼盒', .010, -.140),
    },
    'kitchen_canister': {
        'tea_tin': ('青瓷茶罐', -.045, .170),
        'tea_lid': ('木盖', -.050, -.175),
    },
    'pantry_drawer': {
        'biscuit_box': ('蓝色饼干盒', -.025, .163),
    },
    'pantry_shelf': {
        'olive_bottle': ('绿玻璃瓶', -.005, .105),
        'spice_tub': ('带钮香料盒', .018, -.105),
    },
    'workshop_bridge': {
        'pier_a': ('青立柱', .012, .148),
        'pier_b': ('蓝立柱', .012, -.148),
        'crossbar': ('金色横梁', -.007, 0.),
    },
    'workshop_keying': {
        'insert_a': ('橙色嵌块', -.005, .112),
        'insert_b': ('青色嵌块', -.005, -.112),
    },
}
