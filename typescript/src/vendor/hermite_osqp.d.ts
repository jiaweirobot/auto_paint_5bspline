declare function createModule():Promise<{generate(start:unknown,goal:unknown,config:unknown):import('../osqp-generator').NativeResult}>;
export = createModule;
