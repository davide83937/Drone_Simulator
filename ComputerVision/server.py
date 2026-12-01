import uvicorn
from fastapi import FastAPI, Request


class MyServer:

    def __init__(self, host="0.0.0.0", port=8000):
        self.host = host
        self.port = port

        self.app = FastAPI()

        self._register_routes()

    def _register_routes(self):
        self.app.post("/receiveHead")(self.receiveHead)
        self.app.post("/receiveBottom")(self.receiveBottom)

    async def receiveHead(self, request: Request):
        data = await request.body()

        # Elaborazione

        return {"status": "ok"}

    async def receiveBottom(self, request: Request):
        data = await request.body()

        # Elaborazione

        return {"status": "ok"}

    def run(self):
        uvicorn.run(
            self.app,
            host=self.host,
            port=self.port
        )


