const fs=require('node:fs');
fs.mkdirSync('dist/vendor',{recursive:true});
fs.copyFileSync('src/vendor/hermite_osqp.js','dist/vendor/hermite_osqp.js');
