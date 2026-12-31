// The IMX519 module's tuning, handed to the camera's client in the frame pool (the layout is `metallium_camera::Tuning`'s: see PROVENANCE-FAJITA.md for where the numbers come from).
// Colour temperature curve, line of real lights and tone curve: the Raspberry Pi tuning file `imx519.json` (libcamera, BSD-2-Clause). Colour matrices and lens shading (a fit over the area the
// 1280x720 mode shows): the module's vendor tuning (`com.qti.tuned.semco_imx519.bin`).

/// Where it goes in the pool (`metallium_camera::TUNING_OFFSET`).
pub const TUNING_OFFSET: usize = 0x3F_0000;

#[rustfmt::skip]
pub const TUNING: [i32; 185] = [
    // magic "TUN1", version, black level, filter order (RGGB), start gains red and blue, start, longest and longest viewfinder exposure (lines)
    0x314E_5554, 1, 64, 0, 491, 440, 400, 4000, 1700,
    // (red, blue) gains of real lights
    349, 686,
    411, 538,
    491, 440,
    573, 384,
    664, 345,
    // red/blue ratio (Q8) -> kelvin
    130, 2890,
    196, 3550,
    286, 4500,
    382, 5700,
    492, 7900,
    // colour matrices: kelvin, then 9 values (Q8)
    2400, 406, -169, 19, -84, 284, 56, -53, -202, 511,
    3000, 408, -172, 20, -55, 289, 22, -11, -138, 405,
    4250, 436, -251, 71, -38, 267, 27, 23, -240, 473,
    5450, 396, -116, -24, -51, 359, -52, 6, -150, 400,
    // tone curve (16 bits in, 16 out)
    0, 0, 1024, 5040, 2048, 9338, 3072, 12356,
    4096, 15312, 5120, 18051, 6144, 20790, 7168, 23193,
    8192, 25744, 9216, 27942, 10240, 30035, 11264, 32005,
    12288, 33975, 13312, 35815, 14336, 37600, 15360, 39168,
    16384, 40642, 18432, 43379, 20480, 45749, 22528, 47753,
    24576, 49621, 26624, 51253, 28672, 52698, 30720, 53796,
    32768, 54876, 36864, 57012, 40960, 58656, 45056, 59954,
    49152, 61183, 53248, 62355, 57344, 63419, 61440, 64476,
    65535, 65535,
    // lens shading: three temperatures, three tables of 3 x 5, the frame's half size (Q12)
    3000, 4100, 5500,
    6892, 774, 4946, -2966, 874,
    5994, 1103, 4412, -2787, 1165,
    6099, 887, 4719, -3984, 638,
    5958, 475, 4497, -3360, 538,
    5535, 1031, 4135, -2832, 1035,
    5310, 1121, 4313, -3984, 764,
    6384, 525, 4755, -3460, 473,
    5443, 1243, 4020, -2584, 1166,
    5204, 1383, 4032, -3211, 1000,
    2253, 1720,
];
