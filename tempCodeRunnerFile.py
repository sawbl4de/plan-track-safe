
def main():
    time = str(input("What time is it? "))
    time_norm = convert(time)

    if time_norm >= 7.0 and time_norm <= 8.0:
        print("breakfast time")
    elif time_norm >= 12.0 and time_norm <= 13.0:
            print("lunch time")
    elif time_norm >= 18.0 and time_norm <= 19.0:
            print("dinner time")

def convert(time):
    x,y = time.split(":")
    time_norm = float(x) + float(y) / 60
    return time_norm

if __name__ == "__main__":
    main()