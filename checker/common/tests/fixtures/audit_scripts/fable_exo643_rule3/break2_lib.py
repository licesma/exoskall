def plant_end_link(d, centre=348.00225, half=7.5):
    """An end link with a stop block on the last module's rotor (as gen-v2 dumps one)."""
    m = d['modules'][-1]
    d['end_link'] = {'name': 'end_' + m['label'], 'a': m['label'], 'status': 'planned',
                     'frame_a': {'R': m['R'], 't': m['t']}, 'pad': {'r': 26.0, 'z': [0.0, 8.0]},
                     'stop_block': {'centre_deg': centre, 'half_deg': half, 'r_in': 20.0,
                                    'r_out': 26.0, 'z': [-3.6, 0.0]}, 'mount': None}
    return d
