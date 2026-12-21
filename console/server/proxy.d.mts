import type { IncomingMessage, ServerResponse } from "node:http";
export function proxyEdge(request: IncomingMessage, response: ServerResponse, path: string): Promise<void>;
