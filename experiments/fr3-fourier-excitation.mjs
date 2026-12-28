export const FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC = 0.1 * Math.PI;
export const FR3_FOURIER_COEFFICIENTS = {
  "a": [
    [
      0.3233299987535722,
      -0.007529610717047362,
      -0.23349487600727575,
      -0.06518729455750234,
      -0.017118217471746747
    ],
    [
      0.20314705567656385,
      -0.15918024127703134,
      0.01520916594976341,
      0.12236648672648315,
      -0.18154246707577906
    ],
    [
      0.27335704417733053,
      0.043258290621865696,
      -0.14228941344894247,
      -0.05256713100210716,
      -0.12175879034814666
    ],
    [
      0.1532306568178705,
      -0.025479652975134826,
      0.018942379473599412,
      -0.09019966097737742,
      -0.05649372233895767
    ],
    [
      0.20924186083016502,
      -0.10654438572239694,
      0.08565458200282772,
      -0.14753971404692143,
      -0.040812343063674365
    ],
    [
      0.19655728462377656,
      -0.11627082855273735,
      0.04240053477913459,
      -0.06789116184264979,
      -0.05479582900752401
    ],
    [
      0.2147752069355825,
      0.008591490642350865,
      -0.19749974002889176,
      0.07586933041558834,
      -0.10173628796462997
    ]
  ],
  "b": [
    [
      0.04065373975340851,
      -0.10576685543108812,
      -0.024192876527427094,
      -0.11882001848989555,
      0.14374773493012624
    ],
    [
      -0.025721791385606367,
      -0.013726132511885317,
      0.03405022310410408,
      0.0911927148168078,
      -0.08274949443403327
    ],
    [
      0.15847408079774095,
      0.0046458945496087424,
      -0.053463590096975995,
      0.03026836788657274,
      -0.02568971423046429
    ],
    [
      -0.08353999598270788,
      -0.014685904384530083,
      0.09436222660667212,
      0.09668225535180969,
      -0.1113807792950974
    ],
    [
      0.04331062782248965,
      -0.23976385132505798,
      0.00015640086406707278,
      0.049452922466548636,
      0.047587236473846106
    ],
    [
      -0.03402460887279662,
      0.06953734725287541,
      -0.00542384339689564,
      0.015355034882965753,
      -0.03003973899482606
    ],
    [
      -0.07833977094219974,
      -0.06905614910287151,
      -0.05114446484448362,
      0.058368943257427364,
      0.027281938130336834
    ]
  ]
};

/**
 * Finite Fourier trajectory from a velocity-series parameterization.
 * q(0) equals home. The offset q_i0 is adjusted by the cosine coefficients.
 */
export function fr3FourierReferenceAt(timeSeconds, home) {
  const q = new Float64Array(7);
  const qd = new Float64Array(7);
  const qdd = new Float64Array(7);
  for (let joint = 0; joint < 7; joint += 1) {
    q[joint] = home[joint];
    for (let harmonicIndex = 0; harmonicIndex < 5; harmonicIndex += 1) {
      const harmonic = harmonicIndex + 1;
      const omega = FR3_FOURIER_BASE_FREQUENCY_RAD_PER_SEC * harmonic;
      const a = FR3_FOURIER_COEFFICIENTS.a[joint][harmonicIndex];
      const b = FR3_FOURIER_COEFFICIENTS.b[joint][harmonicIndex];
      q[joint] += a / omega * Math.sin(omega * timeSeconds)
        + b / omega * (1 - Math.cos(omega * timeSeconds));
      qd[joint] += a * Math.cos(omega * timeSeconds) + b * Math.sin(omega * timeSeconds);
      qdd[joint] += omega * (b * Math.cos(omega * timeSeconds) - a * Math.sin(omega * timeSeconds));
    }
  }
  return { q, qd, qdd };
}
