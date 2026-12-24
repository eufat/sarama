# SPDX-License-Identifier: GPL-3.0-only
"""Create a two-op LiteRT model from the policy, without TensorFlow conversion."""

from pathlib import Path
import tflite as t, flatbuffers as fb, numpy as np

D = Path(__file__).resolve().parent
W = np.load(D / "policy.npy").astype("<f4")
b = fb.Builder(2048)


def vec(v):
    b.StartVector(4, len(v), 4)
    for item in reversed(v):
        b.PrependUOffsetTRelative(item)
    return b.EndVector()


def ints(x):
    return b.CreateNumpyVector(np.asarray(x, dtype="<i4"))


def tensor(name, shape, buf=0):
    name = b.CreateString(name)
    shape = ints(shape)
    t.TensorStart(b)
    t.TensorAddName(b, name)
    t.TensorAddShape(b, shape)
    t.TensorAddBuffer(b, buf)
    t.TensorAddType(b, t.TensorType.FLOAT32)
    return t.TensorEnd(b)


def buffer(data=None):
    if data is not None:
        data = b.CreateByteVector(data)
    t.BufferStart(b)
    if data is not None:
        t.BufferAddData(b, data)
    return t.BufferEnd(b)


def code(c):
    t.OperatorCodeStart(b)
    t.OperatorCodeAddBuiltinCode(b, c)
    t.OperatorCodeAddDeprecatedBuiltinCode(b, c)
    return t.OperatorCodeEnd(b)


tensors = vec(
    [
        tensor("clipped_features", [1, 8]),
        tensor("weights", [8, 8], 1),
        tensor("linear", [1, 8]),
        tensor("xy_adjustment", [1, 8]),
    ]
)
buffers = vec([buffer(), buffer(W.tobytes())])
codes = vec([code(t.BuiltinOperator.FULLY_CONNECTED), code(t.BuiltinOperator.TANH)])
t.FullyConnectedOptionsStart(b)
opt = t.FullyConnectedOptionsEnd(b)


def op(idx, inp, out):
    I, O = ints(inp), ints([out])
    t.OperatorStart(b)
    t.OperatorAddOpcodeIndex(b, idx)
    t.OperatorAddInputs(b, I)
    t.OperatorAddOutputs(b, O)
    if not idx:
        t.OperatorAddBuiltinOptionsType(b, t.BuiltinOptions.FullyConnectedOptions)
        t.OperatorAddBuiltinOptions(b, opt)
    return t.OperatorEnd(b)


ops = vec([op(0, [0, 1, -1], 2), op(1, [2], 3)])
I, O = ints([0]), ints([3])
name = b.CreateString("sarama")
t.SubGraphStart(b)
t.SubGraphAddName(b, name)
t.SubGraphAddTensors(b, tensors)
t.SubGraphAddOperators(b, ops)
t.SubGraphAddInputs(b, I)
t.SubGraphAddOutputs(b, O)
graphs = vec([t.SubGraphEnd(b)])
t.ModelStart(b)
t.ModelAddVersion(b, 3)
t.ModelAddSubgraphs(b, graphs)
t.ModelAddBuffers(b, buffers)
t.ModelAddOperatorCodes(b, codes)
b.Finish(t.ModelEnd(b), b"TFL3")
path = D / "policy.tflite"
path.write_bytes(b.Output())
from ai_edge_litert.interpreter import Interpreter

it = Interpreter(model_path=str(path))
it.allocate_tensors()
worst = 0.0
for x in np.random.default_rng(4).uniform(-1, 1, (1000, 1, 8)).astype("f"):
    it.set_tensor(0, x)
    it.invoke()
    worst = max(worst, float(abs(it.get_tensor(3) - np.tanh(x @ W.T)).max()))
print(path.stat().st_size, "bytes. 1000 feature vectors, max absolute error", worst)
assert worst < 1e-5
