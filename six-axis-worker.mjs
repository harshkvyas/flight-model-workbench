import {simulate} from './six-axis.mjs';
self.onmessage = ({data}) => {
  try { self.postMessage({run:simulate(data.inputs,data.hardware)}); }
  catch(error) { self.postMessage({error:error.message}); }
};
