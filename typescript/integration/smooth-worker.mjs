import { generateSmoothPath } from './index.mjs';
self.onmessage = async ({data}) => {
  try {
    self.postMessage({result:await generateSmoothPath(data.start,data.goal,data.options)});
  } catch(error) {
    self.postMessage({error:error instanceof Error?error.message:String(error)});
  }
};
