"""Owning parts (guide part keys) of each flight-pack screw: one table for the guide (build_flight_guide.py) and the
screw check (check_screws.py)."""


def screw_owner(sid):
    """throughPart / intoPart of each flight screw (guide-kit screws[] contract): the viewer shows a finished screw only
    while one of them is drawn and moves it with them, so a screw without owners floats in later steps (2026-11-21:
    all 44 had none; Shawn: "为什么动画里面空中漂浮着很多螺丝")."""
    p, k = sid.rsplit('-', 1)
    k = int(k)
    if p == 'post':
        return dict(throughPart='wing_plate', intoPart='rear_pack')
    if p.startswith('tray-'):
        return dict(throughPart='wing_plate', intoPart=f'tray_{p[-1]}')
    if p.startswith('nac-ear-'):
        sd = p[-1]                                   # build_pack ear order: front +x, front -x, rear +x, rear -x
        return dict(throughPart=f'fan_{"F" if k < 2 else "R"}{sd}', intoPart=f'nacelle_inner_{sd}')
    if p.startswith('lug-'):
        return dict(throughPart='wing_plate', intoPart=f'nacelle_inner_{p[-1]}')
    return {'fcb': dict(throughPart='fc_bracket', intoPart='wing_plate'),
            'fc-standoff': dict(intoPart='fc_bracket'),
            'esc-fc-spacer': dict(intoPart='esc'),             # male end through the ESC into the metal standoff below
            'fc-screw': dict(throughPart='fc', intoPart='esc'),
            'mtf': dict(throughPart='mtf01', intoPart='fc_bracket')}[p]
