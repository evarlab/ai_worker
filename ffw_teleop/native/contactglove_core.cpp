// Pure calculations only: this extension has no ROS, network or device access.
#define PY_SSIZE_T_CLEAN
#include <Python.h>
#include <algorithm>
#include <cmath>
#include <vector>

namespace {
class Sequence {
public:
  explicit Sequence(PyObject * source) : value(PySequence_Fast(source, "Expected a sequence")) {}
  ~Sequence() {Py_XDECREF(value);}
  Sequence(const Sequence &) = delete;
  Sequence & operator=(const Sequence &) = delete;
  Py_ssize_t size() const {return PySequence_Fast_GET_SIZE(value);}
  PyObject * at(Py_ssize_t i) const {return PySequence_Fast_GET_ITEM(value, i);}
  PyObject * value;
};

PyObject * map_angles(PyObject *, PyObject * args)
{
  PyObject * objects[6];
  int clamp;
  if (!PyArg_ParseTuple(args, "OOOOOOp", &objects[0], &objects[1], &objects[2],
      &objects[3], &objects[4], &objects[5], &clamp)) {return nullptr;}
  Sequence values(objects[0]), gains(objects[1]), offsets(objects[2]),
    indices(objects[3]), lower(objects[4]), upper(objects[5]);
  if (!values.value || !gains.value || !offsets.value || !indices.value ||
      !lower.value || !upper.value) {return nullptr;}
  if (values.size() != 20) {
    PyErr_SetString(PyExc_ValueError, "Expected 20 finite ergonomics angles in degrees");
    return nullptr;
  }
  double angles[20];
  for (int i = 0; i < 20; ++i) {
    angles[i] = PyFloat_AsDouble(values.at(i));
    if (PyErr_Occurred()) {return nullptr;}
    if (!std::isfinite(angles[i])) {
      PyErr_SetString(PyExc_ValueError, "Expected 20 finite ergonomics angles in degrees");
      return nullptr;
    }
  }
  const auto count = std::min({gains.size(), offsets.size(), indices.size(), lower.size(), upper.size()});
  PyObject * result = PyList_New(count);
  if (!result) {return nullptr;}
  constexpr double radians = 0.017453292519943295;
  for (Py_ssize_t i = 0; i < count; ++i) {
    const long index = PyLong_AsLong(indices.at(i));
    const double gain = PyFloat_AsDouble(gains.at(i));
    const double offset = PyFloat_AsDouble(offsets.at(i));
    const double lo = PyFloat_AsDouble(lower.at(i));
    const double hi = PyFloat_AsDouble(upper.at(i));
    if (PyErr_Occurred() || index < 0 || index >= 20) {
      Py_DECREF(result);
      if (!PyErr_Occurred()) {PyErr_SetString(PyExc_ValueError, "Invalid ergonomics index");}
      return nullptr;
    }
    const double angle = angles[index] * radians * gain + offset;
    PyObject * value = PyFloat_FromDouble(clamp ? std::max(lo, std::min(hi, angle)) : angle);
    if (!value) {Py_DECREF(result); return nullptr;}
    PyList_SET_ITEM(result, i, value);
  }
  return result;
}

PyObject * slew(PyObject *, PyObject * args)
{
  PyObject * current_object, * target_object;
  double step;
  if (!PyArg_ParseTuple(args, "OOd", &current_object, &target_object, &step)) {return nullptr;}
  Sequence current(current_object), target(target_object);
  if (!current.value || !target.value) {return nullptr;}
  const auto count = std::min(current.size(), target.size());
  PyObject * result = PyList_New(count);
  if (!result) {return nullptr;}
  for (Py_ssize_t i = 0; i < count; ++i) {
    const double a = PyFloat_AsDouble(current.at(i));
    const double b = PyFloat_AsDouble(target.at(i));
    if (PyErr_Occurred()) {Py_DECREF(result); return nullptr;}
    PyObject * value = PyFloat_FromDouble(a + std::max(-step, std::min(step, b-a)));
    if (!value) {Py_DECREF(result); return nullptr;}
    PyList_SET_ITEM(result, i, value);
  }
  return result;
}

PyMethodDef methods[] = {
  {"map_angles", map_angles, METH_VARARGS, "Map degrees, gains, offsets and joint envelopes."},
  {"slew", slew, METH_VARARGS, "Limit each commanded joint step."},
  {nullptr, nullptr, 0, nullptr}
};
PyModuleDef module = {PyModuleDef_HEAD_INIT, "_contactglove_core", nullptr, -1, methods,
  nullptr, nullptr, nullptr, nullptr};
}  // namespace
PyMODINIT_FUNC PyInit__contactglove_core() {return PyModule_Create(&module);}
