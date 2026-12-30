# Copyright (c) 2026 Yanan Li 913842972@qq.com
# SPDX-License-Identifier: Apache-2.0
#
"""One-shot geometry check. Only interacts with the in-memory C fixture."""
import ctypes
import json
from pathlib import Path
import sys

from tools.m6_virtual_usb import R23Controller

LIBRARY = Path(__file__).resolve().parent / '.m6_offline/libm6_r23_sim.so'


def calculate(snapshot):
    # Each invocation has a fresh process, independent of the live MCU session.
    model = R23Controller(LIBRARY)
    session = None
    sequence = 0

    def query(op, **args):
        nonlocal sequence, session
        sequence += 1
        req = dict(v=1, id=sequence, op=op, args=args)
        if session:
            req['session'] = session
        response = ctypes.create_string_buffer(1024)
        n = model.lib.control_dispatch(0x11223344, model.now_ms(),
                                       json.dumps(req, separators=(',', ':')).encode(), response)
        body = json.loads(response.raw[:n])
        if not body.get('ok'):
            raise ValueError(f"{op} {body.get('error')} {body.get('detail') or ''}")
        session = body['session']
        return body.get('data') or {}

    hello = query('HELLO')
    if not snapshot['station'] or snapshot['station'] != hello.get('station'):
        raise ValueError('离线工位模型与实机不匹配')
    cfg = snapshot['config']
    for i, (lo, hi) in enumerate(cfg['limits_deg']):
        if cfg['limit_valid'][i]:
            query('SET_JOINT_LIMIT', axis=i+1, min_deg=lo, max_deg=hi)
    query('SET_HOME', q_deg=cfg['home_deg'])
    observed = query('GET_JOINT_CONFIG')
    for name in ('limits_deg', 'target_limits_deg'):
        if any(abs(a-b) > .0001 for x,y in zip(cfg[name], observed[name]) for a,b in zip(x,y)):
            raise ValueError('离线关节限位与实机不匹配')
    model.lib.set_pose((ctypes.c_float * 6)(*snapshot['start_deg']))
    result = query('PLAN', kind='MOVEJ', q_deg=snapshot['target_deg'],
                   duration_s=snapshot['duration_s'], tool_rev=hello['tool_rev'],
                   zone_rev=hello['zone_rev'])
    # No plan identifiers, permissions, or serial commands leave this process.
    return {k:result[k] for k in ('end_tcp','duration_s')}


if __name__ == '__main__':
    try:
        print(json.dumps(dict(geometry=calculate(json.load(sys.stdin)))))
    except (ValueError, KeyError, OSError) as error:
        print(json.dumps(dict(error=str(error))))
