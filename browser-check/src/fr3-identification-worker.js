import { fitFr3BaseParameters } from '../../experiments/fr3-rnea-regressor.mjs';
import baseParameterMap from '../../experiments/fr3-base-parameter-map.json' with { type: 'json' };

const trainingEndSeconds = 14;
const samples = [];
let labels = null;
let standardReference = null;

function predictRow(row, indices, parameters) {
  let predicted = 0;
  for (let index = 0; index < indices.length; index += 1) {
    predicted += row[indices[index]] * parameters[index];
  }
  return predicted;
}

function fitOffline(throughTimeSeconds) {
  const training = samples.filter((sample) => sample.timeSeconds < trainingEndSeconds);
  if (!training.length) return;

  const result = fitFr3BaseParameters(training, { selectedIndices: baseParameterMap.selectedColumns });
  const validation = samples.filter((sample) => sample.timeSeconds >= trainingEndSeconds);
  let validationSquaredError = 0;
  for (const sample of validation) {
    const residual = sample.torque[0] - predictRow(
      sample.regressor[0], result.selectedIndices, result.selectedParameters,
    );
    validationSquaredError += residual * residual;
  }

  self.postMessage({
    type: 'complete',
    throughTimeSeconds,
    sampleCount: training.length,
    validationSampleCount: validation.length,
    rank: result.rank,
    standardParameterCount: result.standardParameterCount,
    standardLabels: labels,
    conditionEstimate: result.conditionEstimate,
    trainingRmsNm: result.trainingRmsNm,
    validationRmsNm: validation.length
      ? Math.sqrt(validationSquaredError / validation.length)
      : null,
    parameters: result.labels.map((label, index) => ({
      body: label.bodyName,
      parameter: label.parameter,
      kind: label.kind,
      value: result.selectedParameters[index],
      modelReferenceValue: baseParameterMap.baseParameters[index].terms.reduce(
        (sum, term) => sum + term.coefficient * standardReference[term.standardColumn], 0,
      ),
      expression: baseParameterMap.baseParameters[index].terms.map(({ standardColumn, coefficient }) => {
        const standard = labels[standardColumn];
        return { body: standard.bodyName, parameter: standard.parameter, kind: standard.kind, coefficient };
      }),
    })),
  });
}

self.addEventListener('message', (event) => {
  const message = event.data;
  if (message.type === 'labels') {
    labels = message.labels;
  } else if (message.type === 'standard-reference') {
    standardReference = message.parameters;
  } else if (message.type === 'sample') {
    if (Math.abs(message.velocity) < 0.05) return;
    samples.push({
      sampleIndex: message.sampleIndex,
      timeSeconds: message.timeSeconds,
      regressor: [message.regressor],
      torque: [message.torque],
      labels,
    });
  } else if (message.type === 'finish') {
    try {
      fitOffline(message.throughTimeSeconds);
    } catch (error) {
      self.postMessage({ type: 'error', message: error instanceof Error ? error.message : String(error) });
    }
  } else if (message.type === 'reset') {
    samples.length = 0;
    labels = null;
    standardReference = null;
    self.postMessage({ type: 'reset' });
  }
});
