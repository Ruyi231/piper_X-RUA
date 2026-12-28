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
