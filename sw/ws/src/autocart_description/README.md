# autocart_description (PLACEHOLDER)

`urdf/autocart.urdf.xacro` follows the frame names, parents and joint conventions of `sw/CONTRACT.md` 2.2/2.4 with
the rev2 numbers, except the head, which follows head rev3.1 (pan axis 25 mm forward, optical centre from
`cad/out/head_report.json`, -40 deg tilt, PORTRAIT optical frame). The integration stage overwrites it from the CAD (`sw/tools/cad_to_urdf.py`); keep the frame names.

Args: `tilt` (default **false**, spec: fixed tilt), `head_tilt_fixed` (**-0.698** rad = head rev3.1 -40 deg),
`head_cam_x_up` (false; portrait C270 raw-image orientation, check on day 1), `arm_two_stage` (false),
`pan_limit` (2.042 = +-117 deg soft, constants `pan.limit`; elec rev C10: STS3215 7.4 V head servo, was SER0044), `arm_max` (0.330).

    ros2 launch autocart_description description.launch.py
