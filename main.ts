import { mkdirSync, readFileSync, writeFileSync } from 'node:fs';
import { Solver } from './solver.ts';

const solver = new Solver();
for (let k = 1; k <= 10; k++) {
  const id = 'i' + String(k).padStart(3, '0');
  const cube = readFileSync('/input/' + id + '/cube.txt', 'utf8').trim();
  const answer = solver.solve(cube);
  mkdirSync('/output/' + id, { recursive: true });
  writeFileSync('/output/' + id + '/solution.txt', answer + '\n');
}
