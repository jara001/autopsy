import unittest

from autopsy.reconfigure import DoubleP, Parameter, StrP


class TestParameterTypeErrors(unittest.TestCase):
    def test_wrong_value_identifies_parameter(self):
        for param in (StrP("label", "text"), DoubleP("gain", 0.5)):
            with self.subTest(name=param.name):
                previous = param.value
                with self.assertRaises(ValueError) as error:
                    param.value = 1
                self.assertIn(param.name, str(error.exception))
                self.assertIn(param.type.__name__, str(error.exception))
                self.assertIn("1", str(error.exception))
                self.assertEqual(param.value, previous)

    def test_wrong_bound_identifies_parameter(self):
        param = DoubleP("threshold", 0.0)
        for bound in ("min", "max"):
            with self.subTest(bound=bound):
                previous = getattr(param, bound)
                with self.assertRaisesRegex(ValueError, "threshold"):
                    setattr(param, bound, "wrong")
                self.assertEqual(getattr(param, bound), previous)

    def test_wrong_default_identifies_parameter(self):
        with self.assertRaisesRegex(TypeError, "offset"):
            Parameter("offset", 1, float)

    def test_valid_update_still_works(self):
        param = DoubleP("gain", 0.5)
        param.value = 0.75
        self.assertEqual(param.value, 0.75)
