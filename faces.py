def convert(text: str) -> str:
    return text.replace(":)", "🙂").replace(":(", "🙁")


def main() -> None:
    text = input()
    print(convert(text))


main()
