class CartPole:
    def __init__(self, m=1.0, M=5.0, L=2.0):
        self.m = m
        self.M = M
        self.L = L

    def total_mass(self):
        return self.m + self.M


cp1 = CartPole()
cp2 = CartPole(m=2.0)

print(cp1.m, cp1.M, cp1.L)
print(cp2.m, cp2.M, cp2.L)
print(cp1.total_mass())
print(cp2.total_mass())


class Dog:

    def __init__(self, name):
        tricks = []
        self.name = name

    def add_trick(self, trick):
        self.tricks.append(trick)

fido = Dog("Fido")
buddy = Dog("Buddy")
fido.add_trick("roll over")
print(buddy.tricks)

